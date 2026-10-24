"""把板端定位回放二进制、紧凑地形与真值轨迹传到 LicheeRV Nano 并运行，取回结果 JSON。

用法：python scripts/run_board_localization.py --output build/board-localization-20261024/board-transit-v1 --seconds 10 --vehicles 1
需要目标板可达、known_hosts 已记录其主机键，并可通过 NANO_SSH_PASSWORD（默认 root）登录。
上传目录为 /root/board-localization/<时间戳>，不覆盖 10/23 板端测试数据。
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import posixpath
import sys
import time

import paramiko

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_KNOWN_HOSTS = ROOT / "downloads/nano-ram-recovery/known_hosts"
DEFAULT_BINARY = ROOT / "build/research-riscv64/board_localization_replay"
DEFAULT_MAP = ROOT / "build/board-localization-20261024/terrain_rmuc2027.rmtmap"
DEFAULT_TRAJECTORY = ROOT / "simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def run(client, command, timeout=120):
    _stdin, stdout, stderr = client.exec_command(command, timeout=timeout)
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    return out, err


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument("--binary", type=Path, default=DEFAULT_BINARY)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP)
    parser.add_argument("--trajectory", type=Path, default=DEFAULT_TRAJECTORY)
    parser.add_argument("--output", type=Path, required=True, help="本地结果目录")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--start", type=float, default=7.0)
    parser.add_argument("--eval-start", type=float, default=3.0)
    parser.add_argument("--tof-hz", type=float, default=15.0)
    parser.add_argument("--vehicles", type=int, default=1)
    parser.add_argument("--paced", default="0")
    parser.add_argument("--password-env", default="NANO_SSH_PASSWORD")
    args = parser.parse_args()

    for path in (args.binary, args.map, args.trajectory, args.known_hosts):
        if not path.is_file():
            parser.error("missing input: " + str(path))

    stamp = time.strftime("%Y%m%d-%H%M%S")
    remote_dir = "/root/board-localization/" + stamp
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = {
        "stamp": stamp,
        "host": args.host,
        "remote": remote_dir,
        "inputs": {
            "binary": {"path": str(args.binary), "bytes": args.binary.stat().st_size,
                       "sha256": sha256(args.binary)},
            "map": {"path": str(args.map), "bytes": args.map.stat().st_size,
                    "sha256": sha256(args.map)},
            "trajectory": {"path": str(args.trajectory), "bytes": args.trajectory.stat().st_size,
                           "sha256": sha256(args.trajectory)},
        },
        "arguments": {
            "seconds": args.seconds, "start": args.start, "eval_start": args.eval_start,
            "tof_hz": args.tof_hz, "vehicles": args.vehicles, "paced": args.paced,
        },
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
        out, _err = run(client, "mkdir -p " + remote_dir + " && uname -m && head -3 /proc/meminfo")
        manifest["device"] = out.strip()
        sftp = client.open_sftp()
        for local, name in ((args.binary, "board_localization_replay"),
                            (args.map, "terrain.rmtmap"),
                            (args.trajectory, "truth.jsonl")):
            sftp.put(str(local), posixpath.join(remote_dir, name))
            print("uploaded", name, local.stat().st_size)
        sftp.close()

        run(client, "chmod +x " + remote_dir + "/board_localization_replay")
        command = " ".join([
            remote_dir + "/board_localization_replay",
            "--map", remote_dir + "/terrain.rmtmap",
            "--trajectory", remote_dir + "/truth.jsonl",
            "--output", remote_dir + "/result.json",
            "--start", str(args.start),
            "--seconds", str(args.seconds),
            "--eval-start", str(args.eval_start),
            "--tof-hz", str(args.tof_hz),
            "--vehicles", str(args.vehicles),
            "--paced", str(args.paced),
        ])
        started = time.time()
        out, err = run(client, command, timeout=max(300, int(args.seconds) * 60 + 300))
        manifest["wall_s"] = time.time() - started
        manifest["stdout"] = out
        manifest["stderr"] = err
        print("remote wall_s", round(manifest["wall_s"], 2))
        if err.strip():
            print("stderr:", err.strip()[:2000])

        local_result = args.output / "result.json"
        sftp = client.open_sftp()
        sftp.get(posixpath.join(remote_dir, "result.json"), str(local_result))
        sftp.close()
        out, _err = run(client, "free -k | head -2")
        manifest["device_after"] = out.strip()
        result = json.loads(local_result.read_text(encoding="utf-8"))
        manifest["result"] = {
            "map": result.get("map"),
            "memory": result.get("memory"),
            "loop": result.get("loop"),
            "tof": result.get("tof"),
            "xy_rmse_m": result.get("xy_rmse_m"),
            "max_xy_error_m": result.get("max_xy_error_m"),
            "xy_valid_fraction": result.get("xy_valid_fraction"),
            "samples": result.get("samples"),
        }
        print(json.dumps(manifest["result"], ensure_ascii=False, indent=1))
    finally:
        client.close()

    (args.output / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print("manifest:", args.output / "manifest.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
