"""板端定位回放 A/B：同一工具链下前后两个二进制在板上的对比。

用法（单行，可直接复制）：
  python scripts/run_board_localization_ab.py --baseline build/localization-realtime-riscv64/baseline/board_localization_replay --new build/localization-realtime-riscv64/board_localization_replay --map build/board-localization-20261024/terrain_rmuc2027.rmtmap --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl --measurements build/localization-realtime-host/recompute/frames.jsonl --output build/localization-realtime-host/board-ab

一次上传后依次运行 baseline/new × synth/file × paced 0/1，并交错 baseline 与 new，减小环境漂移。
上传后逐个核对远端与本地 SHA-256，下载结果后再核对两侧哈希；下载结果与 manifest 一并落盘。
需要目标板可达、known_hosts 已记录其主机键，并可通过 NANO_SSH_PASSWORD（默认 root）登录。
"""

import argparse
import json
import os
import posixpath
import sys
import time
from pathlib import Path

import paramiko

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_board_localization import (  # noqa: E402  (需要先加入 scripts 目录)
    DEFAULT_KNOWN_HOSTS,
    run,
    sha256,
    verify_remote_matches_local,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument("--baseline", type=Path, required=True, help="优化前二进制")
    parser.add_argument("--new", type=Path, required=True, help="优化后二进制")
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--trajectory", type=Path, required=True)
    parser.add_argument("--measurements", type=Path, default=None,
                        help="可选：预生成 ToF 量测文件，用于 file 模式")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--start", type=float, default=7.0)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--eval-start", type=float, default=3.0)
    parser.add_argument("--tof-hz", type=float, default=15.0)
    parser.add_argument("--vehicles", type=int, default=1)
    parser.add_argument("--password-env", default="NANO_SSH_PASSWORD")
    args = parser.parse_args()

    for path in (args.baseline, args.new, args.map, args.trajectory, args.known_hosts):
        if not path.is_file():
            parser.error("missing input: " + str(path))
    if args.measurements is not None and not args.measurements.is_file():
        parser.error("missing measurements: " + str(args.measurements))

    args.output.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    remote_dir = "/root/board-localization/" + stamp
    uploads = [(args.baseline, "replay_baseline"), (args.new, "replay_new"),
               (args.map, "terrain.rmtmap"), (args.trajectory, "truth.jsonl")]
    if args.measurements is not None:
        uploads.append((args.measurements, "measurements.jsonl"))

    manifest = {
        "stamp": stamp,
        "host": args.host,
        "remote": remote_dir,
        "inputs": {name: {"path": str(local), "bytes": local.stat().st_size, "sha256": sha256(local)}
                   for local, name in uploads},
        "arguments": {"start": args.start, "seconds": args.seconds, "eval_start": args.eval_start,
                      "tof_hz": args.tof_hz, "vehicles": args.vehicles},
        "configurations": [],
    }

    client = paramiko.SSHClient()
    client.load_host_keys(str(args.known_hosts))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    client.connect(args.host, username="root",
                   password=os.environ.get(args.password_env, "root"),
                   timeout=10, banner_timeout=15, auth_timeout=15,
                   look_for_keys=False, allow_agent=False)
    client.get_transport().set_keepalive(15)
    try:
        out, err, status = run(client, "mkdir -p " + remote_dir + " && uname -m && free -k | head -2")
        if status != 0:
            raise RuntimeError("remote setup failed: " + err.strip())
        manifest["device_before"] = out.strip()
        sftp = client.open_sftp()
        for local, name in uploads:
            sftp.put(str(local), posixpath.join(remote_dir, name))
            print("uploaded", name, local.stat().st_size)
        sftp.close()

        remote_inputs = {}
        for local, name in uploads:
            remote_inputs[name] = verify_remote_matches_local(client, posixpath.join(remote_dir, name), local)
        manifest["remote_inputs"] = remote_inputs
        print("verified remote hashes")
        out, err, status = run(client, "chmod +x " + remote_dir + "/replay_baseline " + remote_dir + "/replay_new")
        if status != 0:
            raise RuntimeError("chmod failed: " + err.strip())

        modes = ["synth"] + (["file"] if args.measurements is not None else [])
        # 交错 baseline/new：同一 (mode, paced) 下两个二进制紧挨着跑，减小环境漂移带来的偏差。
        configurations = []
        for mode in modes:
            for paced in ("0", "1"):
                for binary, label in (("replay_baseline", "baseline"), ("replay_new", "new")):
                    configurations.append((binary, label, mode, paced))

        for binary, label, mode, paced in configurations:
            result_name = "result_{}_{}_{}.json".format(label, mode, paced)
            command = " ".join([
                remote_dir + "/" + binary,
                "--map", remote_dir + "/terrain.rmtmap",
                "--trajectory", remote_dir + "/truth.jsonl",
                "--output", posixpath.join(remote_dir, result_name),
                "--start", str(args.start), "--seconds", str(args.seconds),
                "--eval-start", str(args.eval_start), "--tof-hz", str(args.tof_hz),
                "--vehicles", str(args.vehicles), "--paced", paced,
            ])
            if mode == "file":
                command += " --measurements " + remote_dir + "/measurements.jsonl"
            started = time.time()
            out, err, status = run(client, command, timeout=max(600, int(args.seconds) * 60 + 300))
            remote_wall = time.time() - started
            if status != 0:
                raise RuntimeError("{} {} paced={} exited {}: {}".format(
                    label, mode, paced, status, err.strip()[:400]))
            local_result = args.output / result_name
            sftp = client.open_sftp()
            sftp.get(posixpath.join(remote_dir, result_name), str(local_result))
            sftp.close()
            payload = json.loads(local_result.read_text(encoding="utf-8"))
            record = {
                "binary": label, "mode": mode, "paced": paced,
                "exit_status": status, "remote_wall_s": remote_wall,
                "result": {key: payload.get(key) for key in
                           ("map", "loop", "timing", "memory", "measurement", "tof",
                            "xy_rmse_m", "max_xy_error_m", "xy_valid_fraction", "samples", "vehicles")},
                "result_sha256": verify_remote_matches_local(
                    client, posixpath.join(remote_dir, result_name), local_result),
            }
            manifest["configurations"].append(record)
            print("{} {:5s} paced={} exit={} remote_wall={:.1f}s estimator_s={:.4f} wall_s={:.3f} rmse={}".format(
                label, mode, paced, status, remote_wall, payload["loop"]["estimator_s"],
                payload["loop"]["wall_s"], payload["xy_rmse_m"]))

        out, _err, _status = run(client, "free -k | head -2; cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null")
        manifest["device_after"] = out.strip()
    finally:
        client.close()

    (args.output / "board-ab.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    print("manifest:", args.output / "board-ab.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
