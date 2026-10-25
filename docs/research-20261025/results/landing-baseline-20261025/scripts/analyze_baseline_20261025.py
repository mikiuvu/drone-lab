import json, os, math, bisect, collections
RUN = r"D:\Robomaster code\drone\simulation\runtime\run_20261025_133204"
HOME = (-1.1923819999999998, -1.032375)

truth=[]; est=[]; fusion=[]; tof=[]
with open(os.path.join(RUN,"truth_evaluation_only.jsonl"),encoding="utf-8") as fh:
    for line in fh:
        r=json.loads(line)
        if r["vehicle"]==0: truth.append(r)
with open(os.path.join(RUN,"companion_0.jsonl"),encoding="utf-8") as fh:
    for line in fh:
        if not line.strip(): continue
        r=json.loads(line); k=r.get("kind")
        if k=="estimate": est.append(r)
        elif k=="fusion": fusion.append(r)
        elif k=="tof_input": tof.append(r)
for s in (truth,est,fusion,tof): s.sort(key=lambda r: r["sim_time_us"])
tt=[r["sim_time_us"] for r in truth]; et=[r["sim_time_us"] for r in est]
print("truth rows",len(truth),"est",len(est),"fusion",len(fusion),"tof_input",len(tof))
if tof: print("tof_input span %.3f .. %.3f s (n=%d)"%(tof[0]["sim_time_us"]/1e6,tof[-1]["sim_time_us"]/1e6,len(tof)))

phases=[]
with open(os.path.join(RUN,"team_mission.jsonl"),encoding="utf-8") as fh:
    for line in fh:
        if not line.strip(): continue
        r=json.loads(line); c=r.get("commands",[{}])[0]
        key=(c.get("phase"),c.get("active_vehicle"))
        if not phases or phases[-1][1]!=key: phases.append((r["sim_time_us"],key))
print("phases (t>100s):")
for t,k in phases:
    if t/1e6>100: print("  %8.3f %s"%(t/1e6,k))

def nearest(rows,times,stamp): return rows[min(bisect.bisect_left(times,stamp),len(rows)-1)]
print()
print("t     | truth x,y,z            | t_home | est err_xy err_z | mode          xyv/struct unc   | fusion(reason xN)")
for stamp in range(108_000_000, truth[-1]["sim_time_us"]+1, 500_000):
    t=nearest(truth,tt,stamp); e=nearest(est,et,stamp)
    fr=[f for f in fusion if stamp-500_000<f["sim_time_us"]<=stamp]
    freason=",".join("%sx%d"%(k,v) for k,v in sorted(collections.Counter(
        ("ACC" if f.get("accepted") else (f.get("reason") or "?")) for f in fr).items()))
    th=math.hypot(t["x_m"]-HOME[0],t["y_m"]-HOME[1])
    print("%6.2f | %7.3f %7.3f %6.3f | %5.3f | %+6.3f %+6.3f %+6.3f | %-13s %d/%d %5.3f | %s"%(
        stamp/1e6,t["x_m"],t["y_m"],t["z_m"],th,e["x_m"]-t["x_m"],e["y_m"]-t["y_m"],e["z_m"]-t["z_m"],
        e["localization_mode"],int(e["xy_valid"]),int(e["xy_structural_valid"]),e["xy_uncertainty_m"],freason))
