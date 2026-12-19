"""Host 计时窗口：在同一个 Linux 进程内等负载稳定，再用 taskset 固定单核跑既有 corpus_timing。

保持同一进程可避免 WSL VM 被空闲回收后冷启动污染测量。先短轮询 /proc/uptime、/proc/stat
空闲度与任务重进程（编译/回放），稳定后对 SAH8 vs cap4、SAH8 vs cap2 各跑 4 对 AB/BA。
地图加载与语料解析都在计时之外，由既有 corpus_timing 处理；这里只负责窗口稳定、单核绑定、
原始结果留存与简短阶段输出。最多等待 180s，仍不稳定就记录 preflight 并放弃计时。

用法：
  python3 host_window.py
"""

import json
import os
import subprocess
import time

REPO = "/mnt/d/Robomaster code/drone"
ROOT = REPO + "/work/tof-sah-leaf-20261025"
TOOLS = REPO + "/build/tof-bvh-sah-20261024/wsl-build"
CORPUS = REPO + "/build/tof-bvh-quality-20261024/raw-corrected-20261024-215440/bvh-rays.jsonl"
BASELINE = REPO + "/build/tof-bvh-sah-20261024/sah-map/terrain_rmuc2027.sah.rmtmap"
CANDIDATES = {"sah4": ROOT + "/maps/terrain_rmuc2027.sah4.rmtmap",
              "sah2": ROOT + "/maps/terrain_rmuc2027.sah2.rmtmap"}
EXPECTED_RAYS = 50299
EXPECTED_FOUND = 49724
PAIRS = 4
SETTLE_LIMIT_S = 180
MIN_UPTIME_S = 30.0
MAX_BUSY = 0.05
POLL_S = 3.0
HEAVY = ("g++", "cc1plus", "cc1", "ninja", "cmake", "clang", "corpus_timing",
         "probe_count", "trace_variant", "replay_trace", "sah_leaf")


def log(message):
    print(message, flush=True)


def uptime_s():
    with open("/proc/uptime", encoding="ascii") as handle:
        return float(handle.read().split()[0])


def cpu_snapshot():
    with open("/proc/stat", encoding="ascii") as handle:
        fields = [int(value) for value in handle.readline().split()[1:]]
    idle = fields[3] + (fields[4] if len(fields) > 4 else 0)
    return idle, sum(fields)


def busy_fraction(sample_s):
    idle0, total0 = cpu_snapshot()
    time.sleep(sample_s)
    idle1, total1 = cpu_snapshot()
    delta = total1 - total0
    return 0.0 if delta <= 0 else 1.0 - (idle1 - idle0) / delta


def heavy_processes():
    found = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/comm", encoding="ascii") as handle:
                comm = handle.read().strip()
        except OSError:
            continue
        if comm in HEAVY:
            found.append(f"{entry}:{comm}")
    return found


def choose_cpu():
    allowed = sorted(os.sched_getaffinity(0))
    return allowed[-1], allowed


def run_timing(cpu, tag, candidate, preflight):
    out_path = f"{ROOT}/raw/timing-{tag}.json"
    command = ["taskset", "-c", str(cpu), f"{TOOLS}/corpus_timing", BASELINE, candidate, CORPUS,
               str(PAIRS), out_path, str(EXPECTED_RAYS), str(EXPECTED_FOUND)]
    log(f"[timing] {tag} -> {out_path}")
    result = subprocess.run(command, capture_output=True, text=True)
    log("  " + result.stdout.strip())
    if result.returncode != 0:
        log("  stderr: " + result.stderr.strip())
    record = {"tag": tag, "returncode": result.returncode, "output": out_path}
    if os.path.exists(out_path):
        with open(out_path, encoding="utf-8") as handle:
            data = json.load(handle)
        record["baseline_runs_ms"] = data["baseline_runs_ms"]
        record["candidate_runs_ms"] = data["candidate_runs_ms"]
        record["baseline_mean_ms"] = sum(data["baseline_runs_ms"]) / len(data["baseline_runs_ms"])
        record["candidate_mean_ms"] = sum(data["candidate_runs_ms"]) / len(data["candidate_runs_ms"])
        record["baseline_median_ms"] = data["baseline_median_ms"]
        record["candidate_median_ms"] = data["candidate_median_ms"]
        record["checksum_stable"] = data["checksum_stable"]
        record["baseline_checksum"] = data["baseline_checksum"]
        record["candidate_checksum"] = data["candidate_checksum"]
        record["baseline_found"] = data["baseline_found"]
        record["candidate_found"] = data["candidate_found"]
    preflight["timing"].append(record)
    return record


def main():
    cpu, allowed = choose_cpu()
    preflight = {"status": "unknown", "nproc": os.cpu_count(), "allowed_cpus": allowed, "pinned_cpu": cpu,
                 "min_uptime_s": MIN_UPTIME_S, "max_busy": MAX_BUSY, "settle_limit_s": SETTLE_LIMIT_S,
                 "pairs": PAIRS, "timing": []}
    log(f"[preflight] nproc={os.cpu_count()} allowed={allowed[0]}-{allowed[-1]} pin_cpu={cpu}")
    started = time.monotonic()
    settled = False
    while time.monotonic() - started < SETTLE_LIMIT_S:
        age = uptime_s()
        busy = busy_fraction(2.0)
        heavy = heavy_processes()
        log(f"[settle] uptime={age:.0f}s busy={busy:.3f} heavy={heavy or 'none'}")
        if age >= MIN_UPTIME_S and busy <= MAX_BUSY and not heavy:
            settled = True
            break
        time.sleep(POLL_S)
    preflight["settle_seconds"] = round(time.monotonic() - started, 1)
    preflight["uptime_at_start_s"] = round(uptime_s(), 1)
    if not settled:
        preflight["status"] = "not_measured"
        preflight["reason"] = "host did not settle within limit; timing not measured"
        log("[preflight] host not settled within limit; timing not measured")
    else:
        preflight["status"] = "measured"
        for tag, candidate in CANDIDATES.items():
            run_timing(cpu, tag, candidate, preflight)
    with open(f"{ROOT}/raw/host-window-preflight.json", "w", encoding="utf-8") as handle:
        json.dump(preflight, handle, indent=2)
        handle.write("\n")
    log(f"[done] status={preflight['status']} -> {ROOT}/raw/host-window-preflight.json")
    return 0 if settled else 3


if __name__ == "__main__":
    raise SystemExit(main())
