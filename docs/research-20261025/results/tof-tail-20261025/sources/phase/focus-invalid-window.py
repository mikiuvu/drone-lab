import json, math, sys

def load_truth(path, vehicle=0):
    out = []
    for line in open(path, encoding="utf-8"):
        line = line.strip()
        if not line: continue
        r = json.loads(line)
        if r.get("vehicle") != vehicle: continue
        out.append((r["sim_time_us"]*1e-6, r["x_m"], r["y_m"]))
    out.sort(key=lambda x: x[0]); return out

def truth_at(s, t):
    if t <= s[0][0]: return s[0][1], s[0][2]
    if t >= s[-1][0]: return s[-1][1], s[-1][2]
    lo, hi = 0, len(s)-1
    while lo+1 < hi:
        m = (lo+hi)//2
        if s[m][0] <= t: lo = m
        else: hi = m
    t0,x0,y0 = s[lo]; t1,x1,y1 = s[hi]
    f = (t-t0)/(t1-t0)
    return x0+f*(x1-x0), y0+f*(y1-y0)

def load_ticks(path):
    out = []
    for line in open(path, encoding="utf-8"):
        line = line.strip()
        if not line: continue
        r = json.loads(line)
        if r.get("kind") == "tick": out.append(r)
    out.sort(key=lambda x: x["tick"]); return out

truth = load_truth(sys.argv[1])
for label, path in (("sync", sys.argv[2]), ("phase", sys.argv[3])):
    rows = {}
    for tick in load_ticks(path):
        t_s = tick["t_us"]*1e-6
        tx, ty = truth_at(truth, t_s)
        rows[tick["tick"]] = (math.hypot(tick["pose"][0]-tx, tick["pose"][1]-ty), tick["xy_valid"], tick["mode"])
    print("== " + label + " ==")
    for a, b in ((0, 8), (430, 445), (583, 600)):
        for i in range(a, b+1):
            if i in rows:
                e, v, m = rows[i]
                print(f"  tick={i:4d} t={7.0+i*0.01:6.2f}s err={e:.6f} valid={v} mode={m}")
        print("  ---")
