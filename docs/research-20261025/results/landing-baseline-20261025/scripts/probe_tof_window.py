import json, os, math, bisect, collections
RUN = r"D:\Robomaster code\drone\simulation\runtime\run_20261025_133204"
tof=[]; est=[]
with open(os.path.join(RUN,"companion_0.jsonl"),encoding="utf-8") as fh:
    for line in fh:
        if not line.strip(): continue
        r=json.loads(line); k=r.get("kind")
        if k=="tof_input": tof.append(r)
        elif k=="estimate": est.append(r)
tof.sort(key=lambda r:r["sim_time_us"]); est.sort(key=lambda r:r["sim_time_us"])
print("tof_input total", len(tof), "span %.3f..%.3f s"%(tof[0]["sim_time_us"]/1e6,tof[-1]["sim_time_us"]/1e6))
print("fields:", sorted(tof[0].keys()))
print("estimate_before keys:", sorted(tof[0]["estimate_before"].keys()))
print("peers entries in frame0:", len(tof[0].get("peers",[])))
# window coverage
for a,b in ((108.5,111.5),(109.0,111.5),(110.0,111.5)):
    sel=[r for r in tof if a*1e6<=r["sim_time_us"]<=b*1e6]
    per=collections.Counter(r.get("sensor") for r in sel)
    valid=[sum(1 for c in r["distance_m"] if c>0) for r in sel]
    acc=sum(1 for r in sel if r.get("accepted"))
    print("window %.1f-%.1f s: frames=%d sensors=%s cells_valid=[%d..%d] accepted=%d"%(
        a,b,len(sel),dict(per),(min(valid) if valid else 0),(max(valid) if valid else 0),acc))
# bias onset: first t where |est-truth| > 0.03 sustained 0.5 s
truth=[]
with open(os.path.join(RUN,"truth_evaluation_only.jsonl"),encoding="utf-8") as fh:
    for line in fh:
        r=json.loads(line)
        if r["vehicle"]==0: truth.append(r)
truth.sort(key=lambda r:r["sim_time_us"])
tt=[r["sim_time_us"] for r in truth]; et=[r["sim_time_us"] for r in est]
def near(rows,times,s): return rows[min(bisect.bisect_left(times,s),len(rows)-1)]
onset=None
for s in range(105_000_000,112_000_001,50_000):
    ok=True
    for k in range(10):
        st=s+k*50_000
        t=near(truth,tt,st); e=near(est,et,st)
        if math.hypot(e["x_m"]-t["x_m"],e["y_m"]-t["y_m"])<=0.03: ok=False; break
    if ok: onset=s/1e6; break
print("sustained err_xy>0.03 onset (>=0.5 s):", onset)
# mode/unc at onset-0.5 and onset+1
for st in ((onset-0.5) if onset else 109.0, onset if onset else 109.5, (onset+1.5) if onset else 111.0):
    e=near(est,et,int(st*1e6)); t=near(truth,tt,int(st*1e6))
    print("  t=%.2f mode=%s unc=%.4f err_xy=%.4f truth_home=%.4f truth_z=%.4f"%(
        st,e["localization_mode"],e["xy_uncertainty_m"],
        math.hypot(e["x_m"]-t["x_m"],e["y_m"]-t["y_m"]),
        math.hypot(t["x_m"]+1.1923819999999998,t["y_m"]+1.032375),t["z_m"]))
