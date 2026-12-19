"""把 riscv64 trace driver 与固定输入传到目标板，跑一次 --trace 回放并取回两份产物。

复用 scripts/run_board_localization.py 的连接、哈希与校验助手，不改共享 transport 脚本。
上传后逐个核对远端 SHA-256；结果 JSON 与 trace 取回后再核对两侧哈希，写入本地 manifest。
仓库根由脚本位置向上查找 .git 确定，复制到新的 build 目录后仍可运行。
"""

import argparse
import json
import os
import posixpath
import sys
import time
from pathlib import Path

import paramiko

def find_repo_root(start):
    """从 start 向上查找含 .git 的目录；找不到时明确报错。"""
    for candidate in [start, *start.parents]:
        if (candidate / ".git").exists():
            return candidate
    raise RuntimeError(
        "找不到仓库根：从 {} 向上没有 .git 目录，请在仓库内的 build 目录中运行".format(start)
    )


ROOT = find_repo_root(Path(__file__).resolve().parent)
sys.path.insert(0, str(ROOT / "scripts"))
from run_board_localization import (  # noqa: E402  (需要先加入 scripts 目录)
    DEFAULT_KNOWN_HOSTS,
    run,
    sha256,
    verify_remote_matches_local,
)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--trajectory", type=Path, required=True)
    parser.add_argument("--measurements", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--label", required=True)
    parser.add_argument("--start", type=float, default=7.0)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--eval-start", type=float, default=3.0)
    parser.add_argument("--tof-hz", type=float, default=15.0)
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--vehicles", type=int, default=1)
    parser.add_argument("--paced", default="1")
    parser.add_argument("--password-env", default="NANO_SSH_PASSWORD")
    return parser.parse_args()


def main():
    args = parse_args()
    uploads = [
        (args.binary, "board_localization_trace"),
        (args.map, "terrain.rmtmap"),
        (args.trajectory, "truth.jsonl"),
        (args.measurements, "measurements.jsonl"),
    ]
    for path, _name in uploads:
        if not path.is_file():
            raise FileNotFoundError("missing input: " + str(path))

    stamp = time.strftime("%Y%m%d-%H%M%S")
    remote = "/root/tof-ray-prefilter/{}-{}".format(stamp, args.label)
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = {
        "stamp": stamp,
        "label": args.label,
        "host": args.host,
        "remote": remote,
        "inputs": {name: {"path": str(path), "bytes": path.stat().st_size, "sha256": sha256(path)}
                   for path, name in uploads},
        "arguments": {
            "start": args.start, "seconds": args.seconds, "eval_start": args.eval_start,
            "tof_hz": args.tof_hz, "seed": args.seed, "vehicles": args.vehicles,
            "paced": args.paced,
        },
        "artifacts": {},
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
        out, err, status = run(client, "mkdir -p " + remote + " && uname -m && cat /proc/sys/kernel/random/boot_id")
        if status != 0:
            raise RuntimeError("remote directory setup failed: " + err.strip())
        manifest["device"] = out.strip()

        with client.open_sftp() as sftp:
            for path, name in uploads:
                sftp.put(str(path), posixpath.join(remote, name))
                print("uploaded", name, path.stat().st_size, flush=True)
        manifest["remote_inputs"] = {
            name: verify_remote_matches_local(client, posixpath.join(remote, name), path)
            for path, name in uploads}

        out, err, status = run(client, "chmod +x " + posixpath.join(remote, "board_localization_trace"))
        if status != 0:
            raise RuntimeError("remote chmod failed: " + err.strip())

        command = " ".join([
            posixpath.join(remote, "board_localization_trace"),
            "--map", posixpath.join(remote, "terrain.rmtmap"),
            "--trajectory", posixpath.join(remote, "truth.jsonl"),
            "--output", posixpath.join(remote, "result.json"),
            "--trace", posixpath.join(remote, "trace.jsonl"),
            "--start", str(args.start),
            "--seconds", str(args.seconds),
            "--eval-start", str(args.eval_start),
            "--tof-hz", str(args.tof_hz),
            "--seed", str(args.seed),
            "--vehicles", str(args.vehicles),
            "--paced", str(args.paced),
            "--measurements", posixpath.join(remote, "measurements.jsonl"),
        ])
        manifest["command"] = command
        started = time.time()
        out, err, status = run(client, command, timeout=max(300, int(args.seconds) * 60 + 300))
        manifest["wall_s"] = time.time() - started
        manifest["exit_status"] = status
        manifest["stdout"] = out
        manifest["stderr"] = err
        print("remote exit_status", status, "wall_s", round(manifest["wall_s"], 2), flush=True)
        if status != 0:
            raise RuntimeError("remote trace replay exited with status {}: {}".format(status, err.strip()[:2000]))

        for name in ("result.json", "trace.jsonl"):
            local_path = args.output / name
            with client.open_sftp() as sftp:
                sftp.get(posixpath.join(remote, name), str(local_path))
            manifest["artifacts"][name] = dict(
                {"bytes": local_path.stat().st_size},
                **verify_remote_matches_local(client, posixpath.join(remote, name), local_path))
        out, _err, _status = run(client, "free -k | head -2; cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null; cat /proc/loadavg")
        manifest["device_after"] = out.strip()
    finally:
        client.close()

    (args.output / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    print("trace sha256:", manifest["artifacts"].get("trace.jsonl", {}).get("local_sha256"))
    print("manifest:", args.output / "manifest.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
