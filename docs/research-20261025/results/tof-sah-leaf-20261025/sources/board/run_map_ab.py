"""板端地图 A/B：同一个生产定位二进制，仅切换 --map，交错跑 baseline 与候选。

复用 scripts/run_board_localization.py 的连接、上传、哈希核对与远端执行函数；只改 --map，
不改任何其它参数，也不重编二进制。每次调用比较一个候选：2 对 AB/BA 共 4 次 solo 运行
（不并发 NPU），全部原始结果与 manifest 落在 --output。上传后逐个核对远端 SHA-256，
下载结果后再核对两侧哈希；远端非零退出即记录失败并停止该候选的剩余运行。

用法：
  python3 run_map_ab.py --binary ... --baseline-map ... --candidate-map ... --label sah4 ...
"""

import argparse
import json
import os
import posixpath
import sys
import time
from pathlib import Path

import paramiko

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "scripts"))
from run_board_localization import (  # noqa: E402  (需要先加入 scripts 目录)
    DEFAULT_KNOWN_HOSTS,
    run,
    sha256,
    verify_remote_matches_local,
)

RESULT_KEYS = ("map", "memory", "loop", "timing", "measurement", "tof",
               "xy_rmse_m", "max_xy_error_m", "xy_valid_fraction", "samples")
DEVICE_PROBE = ("cat /proc/sys/kernel/random/boot_id; "
                "cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null; "
                "free -k | head -2")


def probe_device(client):
    out, err, status = run(client, DEVICE_PROBE, timeout=60)
    return {"stdout": out, "stderr": err, "exit_status": status}


def instance_processes(client, remote_dir):
    command = ('for p in /proc/[0-9]*/exe; do '
               'x=$(readlink "$p" 2>/dev/null) || continue; '
               '[ "$x" != "' + remote_dir + '/board_localization_replay" ] || printf "%s\\n" "$p"; done; true')
    out, err, status = run(client, command, timeout=60)
    return {"stdout": out, "stderr": err, "exit_status": status}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--baseline-map", type=Path, required=True)
    parser.add_argument("--candidate-map", type=Path, required=True)
    parser.add_argument("--trajectory", type=Path, required=True)
    parser.add_argument("--measurements", type=Path, required=True)
    parser.add_argument("--label", required=True, help="候选短名，用于结果文件命名")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pairs", type=int, default=2)
    parser.add_argument("--start", type=float, default=7.0)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--eval-start", type=float, default=3.0)
    parser.add_argument("--tof-hz", type=float, default=15.0)
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--vehicles", type=int, default=1)
    parser.add_argument("--paced", default="1")
    parser.add_argument("--dry-run", action="store_true",
                        help="只打印解析后的输入哈希、运行次序与命令模板，不连接板端")
    parser.add_argument("--password-env", default="NANO_SSH_PASSWORD")
    args = parser.parse_args()

    for path in (args.binary, args.baseline_map, args.candidate_map, args.trajectory,
                 args.measurements, args.known_hosts):
        if not path.is_file():
            parser.error("missing input: " + str(path))

    args.output.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    remote_dir = "/root/board-map-ab/" + args.label + "-" + stamp
    uploads = [(args.binary, "board_localization_replay"),
               (args.baseline_map, "terrain_baseline.rmtmap"),
               (args.candidate_map, "terrain_candidate.rmtmap"),
               (args.trajectory, "truth.jsonl"),
               (args.measurements, "measurements.jsonl")]
    manifest = {
        "stamp": stamp,
        "host": args.host,
        "label": args.label,
        "remote": remote_dir,
        "inputs": {name: {"path": str(local), "bytes": local.stat().st_size, "sha256": sha256(local)}
                   for local, name in uploads},
        "arguments": {"start": args.start, "seconds": args.seconds, "eval_start": args.eval_start,
                      "tof_hz": args.tof_hz, "seed": args.seed, "vehicles": args.vehicles,
                      "paced": args.paced, "pairs": args.pairs},
        "runs": [],
    }

    # 交错 baseline/candidate：每对先 A 后 B，下一对先 B 后 A，减小环境漂移。
    schedule = []
    for pair in range(args.pairs):
        order = [("baseline", "terrain_baseline.rmtmap"), ("candidate", "terrain_candidate.rmtmap")]
        if pair % 2 == 1:
            order.reverse()
        schedule.extend(order)
    manifest["schedule"] = [label for label, _map in schedule]

    if args.dry_run:
        print(json.dumps({"inputs": manifest["inputs"], "arguments": manifest["arguments"],
                          "schedule": manifest["schedule"], "remote": remote_dir},
                         ensure_ascii=False, indent=2), flush=True)
        return 0

    client = paramiko.SSHClient()
    manifest["driver_sha256"] = sha256(Path(__file__))
    manifest["measurement_source"] = "fixed-image/simulation replay"
    manifest["failed"] = True
    try:
        client.load_host_keys(str(args.known_hosts))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        client.connect(args.host, username="root",
                       password=os.environ.get(args.password_env, "root"),
                       timeout=10, banner_timeout=15, auth_timeout=15,
                       look_for_keys=False, allow_agent=False)
        client.get_transport().set_keepalive(15)
        out, err, status = run(client, "mkdir -p " + remote_dir + " && uname -m", timeout=60)
        if status != 0:
            raise RuntimeError("remote setup failed: " + err.strip())
        manifest["arch"] = out.strip()
        manifest["device_before"] = probe_device(client)
        sftp = client.open_sftp()
        for local, name in uploads:
            sftp.put(str(local), posixpath.join(remote_dir, name))
            print("uploaded", name, local.stat().st_size, flush=True)
        sftp.close()

        remote_inputs = {}
        for local, name in uploads:
            remote_inputs[name] = verify_remote_matches_local(client, posixpath.join(remote_dir, name), local)
        manifest["remote_inputs"] = remote_inputs
        print("verified remote hashes", flush=True)

        out, err, status = run(client, "chmod +x " + remote_dir + "/board_localization_replay", timeout=60)
        if status != 0:
            raise RuntimeError("chmod failed: " + err.strip())

        failed = False
        for index, (label, map_name) in enumerate(schedule):
            result_name = "result_{}_{}_{}.json".format(args.label, label, index)
            events_name = "events_{}_{}_{}.jsonl".format(args.label, label, index)
            command = " ".join([
                remote_dir + "/board_localization_replay",
                "--map", posixpath.join(remote_dir, map_name),
                "--trajectory", remote_dir + "/truth.jsonl",
                "--output", posixpath.join(remote_dir, result_name),
                "--measurements", remote_dir + "/measurements.jsonl",
                "--loop-events", posixpath.join(remote_dir, events_name),
                "--start", str(args.start), "--seconds", str(args.seconds),
                "--eval-start", str(args.eval_start), "--tof-hz", str(args.tof_hz),
                "--seed", str(args.seed), "--vehicles", str(args.vehicles), "--paced", args.paced,
            ])
            device_before = probe_device(client)
            started = time.time()
            out, err, status = run(client, command, timeout=max(300, int(args.seconds) * 60 + 300))
            remote_wall = time.time() - started
            record = {"index": index, "label": label, "map": map_name, "command": command,
                      "exit_status": status, "remote_wall_s": remote_wall,
                      "stdout": out, "stderr": err, "device_before": device_before}
            manifest["runs"].append(record)
            record["device_after"] = probe_device(client)
            if status != 0:
                record["failure"] = "remote replay exited {}: {}".format(status, err.strip()[:2000])
                print("{} exit={} FAILED".format(label, status), flush=True)
                failed = True
                break
            local_result = args.output / result_name
            local_events = args.output / events_name
            sftp = client.open_sftp()
            sftp.get(posixpath.join(remote_dir, result_name), str(local_result))
            try:
                sftp.get(posixpath.join(remote_dir, events_name), str(local_events))
            except OSError as exc:
                record["events"] = {"missing": True, "error": str(exc)}
                raise
            sftp.close()
            record["result_sha256"] = verify_remote_matches_local(
                client, posixpath.join(remote_dir, result_name), local_result)
            record["events_sha256"] = verify_remote_matches_local(
                client, posixpath.join(remote_dir, events_name), local_events)
            payload = json.loads(local_result.read_text(encoding="utf-8"))
            record["view"] = {key: payload.get(key) for key in RESULT_KEYS}
            loop = payload.get("loop", {})
            timing = payload.get("timing", {})
            print("{} exit=0 remote_wall={:.1f}s ticks/s={} tick_p99={} tick_max={} over_budget={} "
                  "deadline_misses={} rmse={}".format(
                      label, remote_wall, loop.get("ticks_per_second"),
                      timing.get("tick_compute_ms", {}).get("p99"),
                      timing.get("tick_compute_ms", {}).get("max"),
                      loop.get("compute_over_budget_ticks"),
                      loop.get("deadline_misses"), payload.get("xy_rmse_m")), flush=True)

        manifest["failed"] = failed
        manifest["device_after"] = probe_device(client)
        manifest["leftover_processes"] = instance_processes(client, remote_dir)
    except Exception as exc:
        manifest["failed"] = True
        manifest["error"] = type(exc).__name__ + ": " + str(exc)
        raise
    finally:
        try:
            client.close()
        finally:
            (args.output / ("board-map-ab-{}.json".format(args.label))).write_text(
                json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    print("manifest:", args.output / ("board-map-ab-{}.json".format(args.label)), flush=True)
    return 1 if manifest["failed"] else 0


if __name__ == "__main__":
    sys.exit(main())
