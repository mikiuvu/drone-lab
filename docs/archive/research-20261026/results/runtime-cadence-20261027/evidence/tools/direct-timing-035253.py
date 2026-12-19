"""Read-only direct timing around the first OFFBOARD_STREAM_GAP.

Usage: direct-timing.py <run_dir> [--vehicle 3] [--out json]
Uses only recorded fields: imu_input/attitude_input receive_wall_us (steady clock
taken at recvfrom return) and control_intention state emitted per navigation tick.
"""
import argparse, json, math
from pathlib import Path

def rows(path):
    with Path(path).open(encoding="utf-8") as s:
        for n, line in enumerate(s, 1):
            try:
                yield n, json.loads(line)
            except json.JSONDecodeError:
                continue

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("--vehicle", type=int, default=3)
    ap.add_argument("--t0", type=float, default=70.0)
    ap.add_argument("--t1", type=float, default=73.2)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    lo, hi = int(a.t0 * 1e6), int(a.t1 * 1e6)
    imu, att, ctl, est = [], [], [], []
    for n, r in rows(a.run / f"companion_{a.vehicle}.jsonl"):
        k = r.get("kind")
        t = r.get("sim_time_us", -1)
        if k == "imu_input" and lo <= t <= hi:
            imu.append({"line": n, "sim_us": t, "time_usec": r.get("time_usec"),
                        "recv_wall_us": r.get("receive_wall_us")})
        elif k == "attitude_input" and lo <= t <= hi:
            att.append({"line": n, "sim_us": t, "time_boot_ms": r.get("time_boot_ms"),
                        "recv_wall_us": r.get("receive_wall_us")})
        elif k == "control_intention" and lo <= t <= hi:
            ctl.append({"line": n, "sim_us": t, "mode": r.get("mode"),
                        "heartbeat_fresh": r.get("heartbeat_fresh"),
                        "setpoint_gap_latched": r.get("setpoint_gap_latched"),
                        "offboard_active": r.get("offboard_active"),
                        "armed": r.get("armed"), "safe_to_arm": r.get("safe_to_arm"),
                        "native_failsafe_latched": r.get("native_failsafe_latched")})
        elif k == "estimate" and lo <= t <= hi:
            est.append({"line": n, "sim_us": t, "mode": r.get("localization_mode"),
                        "xy_valid": r.get("xy_valid"), "flow_valid": r.get("flow_valid"),
                        "z_valid": r.get("z_valid")})

    def gaps(seq, key="recv_wall_us", sim="sim_us"):
        out = []
        for p, q in zip(seq, seq[1:]):
            entry = {"from_sim_s": p[sim] / 1e6, "to_sim_s": q[sim] / 1e6,
                     "sim_gap_ms": round((q[sim] - p[sim]) / 1e3, 3)}
            if key is not None:
                entry["wall_gap_ms"] = round((q[key] - p[key]) / 1e3, 3)
            out.append(entry)
        return out

    imu_g = gaps(imu); att_g = gaps(att); ctl_g = gaps(ctl, key=None)
    def top(seq, n=6):
        return sorted(seq, key=lambda x: -x.get("wall_gap_ms", x["sim_gap_ms"]))[:n]

    # sim advance per wall second over the whole window
    def rate(seq):
        if len(seq) < 3 or "recv_wall_us" not in seq[0]:
            return None
        w = (seq[-1]["recv_wall_us"] - seq[0]["recv_wall_us"]) / 1e6
        s = (seq[-1]["sim_us"] - seq[0]["sim_us"]) / 1e6
        return {"wall_s": round(w, 3), "sim_s": round(s, 3), "sim_per_wall": round(s / w, 4)}

    latched = [c for c in ctl if c["setpoint_gap_latched"]]
    first_latched = latched[0] if latched else None
    payload = {
        "vehicle": a.vehicle,
        "window_sim_s": [a.t0, a.t1],
        "counts": {"imu_input": len(imu), "attitude_input": len(att),
                   "control_intention": len(ctl), "estimate": len(est)},
        "clock_rate": {"imu": rate(imu), "attitude": rate(att), "control": rate(ctl)},
        "largest_wall_gaps": {"imu_input": top(imu_g), "attitude_input": top(att_g),
                              "control_intention_sim_only": top(ctl_g, 8)},
        "first_setpoint_gap_latched": first_latched,
        "control_rows": ctl,
    }
    a.out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(a.out), "counts": payload["counts"],
                      "clock_rate": payload["clock_rate"],
                      "first_latched": first_latched}, ensure_ascii=False))

if __name__ == "__main__":
    main()
