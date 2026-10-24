"""@file run_npu_forward.py
@brief 在 LicheeRV Nano 上运行常驻 NPU 前向 runner，采集分阶段延迟、整链频率、负载与原始输出张量。
@note 输入为固定测试帧导出的原始 RGB24 回放，不是相机实时采集。
"""

import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import time

import paramiko

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_KNOWN_HOSTS = ROOT / "downloads/nano-ram-recovery/known_hosts"
DEFAULT_RUNNER = ROOT / "build/npu-handoff/tpumlir/npu_forward_runner"
DEFAULT_TIMING_FRAME = ROOT / "build/npu-handoff/tpumlir/armor_frame_rgb.bin"
DEFAULT_VALIDATION_DIR = ROOT / "build/npu-handoff/tpumlir/validation"
DEFAULT_MODELS = (
    "bf16=build/npu-handoff/tpumlir/infantry_v8n_cv181x_BF16.cvimodel"
)
SAFE_TAG = re.compile(r"^[A-Za-z0-9_-]+$")

DEVICE_PROBE = (
    "uname -a; grep -E 'MemTotal|MemAvailable|CmaTotal' /proc/meminfo; "
    "cat /sys/class/thermal/thermal_zone0/temp; "
    "cat /proc/loadavg; "
    "cat /sys/kernel/debug/ion/carveout/alloc_bytes_wm; "
    "cat /sys/kernel/debug/ion/carveout/num_of_buffers"
)


def sha256_of(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def remote_command(client, command, limit=1800):
    _, stdout, stderr = client.exec_command(command, timeout=limit)
    channel = stdout.channel
    deadline = time.monotonic() + limit
    while not channel.exit_status_ready():
        if time.monotonic() > deadline:
            channel.close()
            raise TimeoutError(f"Remote command exceeded {limit}s")
        time.sleep(0.1)
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    return channel.recv_exit_status(), out, err


def parse_models(specification):
    models = []
    for item in specification.split(","):
        item = item.strip()
        if not item:
            continue
        name, _, path = item.partition("=")
        if not path:
            raise ValueError(f"model must be name=path: {item}")
        name = name.strip()
        if not SAFE_TAG.match(name):
            raise ValueError(f"model tag must match [A-Za-z0-9_-]+: {name}")
        models.append((name, Path(path.strip())))
    return models


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument("--runner", type=Path, default=DEFAULT_RUNNER)
    parser.add_argument("--models", default=DEFAULT_MODELS)
    parser.add_argument("--timing-frame", type=Path, default=DEFAULT_TIMING_FRAME)
    parser.add_argument("--validation-dir", type=Path, default=DEFAULT_VALIDATION_DIR)
    parser.add_argument("--timing-iters", type=int, default=200)
    parser.add_argument("--timing-warmup", type=int, default=10)
    parser.add_argument("--image-width", type=int, default=640)
    parser.add_argument("--image-height", type=int, default=480)
    parser.add_argument("--my-color", type=int, default=2)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    models = parse_models(args.models)
    for _name, path in models:
        if not path.is_file():
            raise FileNotFoundError(str(path))
    if not args.runner.is_file():
        raise FileNotFoundError(str(args.runner))
    if not args.timing_frame.is_file():
        raise FileNotFoundError(str(args.timing_frame))

    validation_frames = sorted(args.validation_dir.glob("frame_*_rgb.bin"))
    if not validation_frames:
        raise FileNotFoundError(f"no validation frames in {args.validation_dir}")
    for frame in validation_frames:
        if not SAFE_TAG.match(frame.name.replace(".bin", "")):
            raise ValueError(f"unexpected frame name: {frame.name}")

    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    output = args.output or ROOT / "logs/research-20261023/npu-validation" / stamp
    output.mkdir(parents=True, exist_ok=False)
    remote = f"/root/npu-validation/{stamp}"

    client = paramiko.SSHClient()
    client.load_host_keys(str(args.known_hosts))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    try:
        client.connect(
            args.host,
            username="root",
            password=os.environ.get("NANO_SSH_PASSWORD", "root"),
            timeout=10,
            banner_timeout=15,
            auth_timeout=15,
        )
        client.get_transport().set_keepalive(15)

        status, before, err = remote_command(client, DEVICE_PROBE, limit=120)
        if status != 0:
            raise RuntimeError(f"device probe failed: {err}")
        (output / "device-before.txt").write_text(before, encoding="utf-8")

        status, _, err = remote_command(client, "mkdir -p " + shlex.quote(remote), limit=60)
        if status != 0:
            raise RuntimeError(f"mkdir failed: {err}")

        uploads = {"npu_forward_runner": args.runner,
                   "timing_frame.bin": args.timing_frame}
        for name, path in models:
            uploads[f"{name}.cvimodel"] = path
        for frame in validation_frames:
            uploads[frame.name] = frame

        with client.open_sftp() as sftp:
            for name, path in uploads.items():
                print(f"uploading {name} ({path.stat().st_size} bytes)", flush=True)
                sftp.put(str(path), f"{remote}/{name}")
            sftp.chmod(f"{remote}/npu_forward_runner", 0o755)

        local_hashes = {name: sha256_of(path) for name, path in uploads.items()}
        listing = " ".join(shlex.quote(name) for name in uploads)
        status, remote_text, err = remote_command(
            client, f"cd {shlex.quote(remote)} && sha256sum {listing}", limit=300)
        if status != 0:
            raise RuntimeError(f"remote sha256sum failed: {err}")
        remote_hashes = {}
        for line in remote_text.splitlines():
            parts = line.split()
            if len(parts) == 2:
                remote_hashes[parts[1].lstrip("*")] = parts[0]
        mismatched = {name: {"local": local_hashes[name], "remote": remote_hashes.get(name)}
                      for name in uploads if remote_hashes.get(name) != local_hashes[name]}
        if mismatched:
            raise RuntimeError(f"remote/local sha256 mismatch: {mismatched}")
        (output / "remote-sha256.txt").write_text(remote_text, encoding="utf-8")

        reports = {}
        for name, _path in models:
            print(f"--- timing run: {name} ---", flush=True)
            command = (
                f"cd {shlex.quote(remote)} && ./npu_forward_runner --model {name}.cvimodel "
                f"--image-rgb timing_frame.bin --image-width {args.image_width} "
                f"--image-height {args.image_height} --my-color {args.my_color} "
                f"--iters {args.timing_iters} --warmup {args.timing_warmup} "
                f"--dump-output {name}_timing_output.bin --report {name}_timing.json"
            )
            status, out, err = remote_command(client, command)
            (output / f"{name}_timing.stdout.txt").write_text(out, encoding="utf-8")
            (output / f"{name}_timing.stderr.txt").write_text(err, encoding="utf-8")
            if status != 0:
                raise RuntimeError(f"{name} timing run exited {status}: {err}")

            print(f"--- validation frames: {name} ---", flush=True)
            for frame in validation_frames:
                tag = frame.name.replace("_rgb.bin", "")
                command = (
                    f"cd {shlex.quote(remote)} && ./npu_forward_runner --model {name}.cvimodel "
                    f"--image-rgb {shlex.quote(frame.name)} --image-width {args.image_width} "
                    f"--image-height {args.image_height} --my-color {args.my_color} "
                    f"--iters 2 --warmup 1 "
                    f"--dump-output {name}_{tag}_output.bin --report {name}_{tag}.json"
                )
                status, out, err = remote_command(client, command)
                if status != 0:
                    raise RuntimeError(f"{name}/{tag} exited {status}: {err}")
                (output / f"{name}_{tag}.stdout.txt").write_text(out, encoding="utf-8")
            reports[name] = [frame.name for frame in validation_frames]

        status, after, err = remote_command(client, DEVICE_PROBE, limit=120)
        if status != 0:
            raise RuntimeError(f"device probe failed: {err}")
        (output / "device-after.txt").write_text(after, encoding="utf-8")

        with client.open_sftp() as sftp:
            remote_files = sftp.listdir(remote)
            for entry in remote_files:
                if entry.endswith(".json") or entry.endswith("_output.bin"):
                    sftp.get(f"{remote}/{entry}", str(output / entry))

        manifest = {
            "date": dt.datetime.now().astimezone().isoformat(),
            "host": args.host,
            "remote": remote,
            "timing_iters": args.timing_iters,
            "timing_warmup": args.timing_warmup,
            "my_color": args.my_color,
            "input_mode": "offline replay of fixed test frames",
            "runner": {"path": str(args.runner), "bytes": args.runner.stat().st_size,
                       "sha256": sha256_of(args.runner)},
            "models": {name: {"path": str(path), "bytes": path.stat().st_size,
                              "sha256": sha256_of(path)} for name, path in models},
            "timing_frame": {"path": str(args.timing_frame),
                             "bytes": args.timing_frame.stat().st_size,
                             "sha256": sha256_of(args.timing_frame)},
            "validation_frames": [{"name": f.name, "bytes": f.stat().st_size,
                                   "sha256": sha256_of(f)} for f in validation_frames],
            "remote_sha256_file": "remote-sha256.txt",
            "remote_hashes_verified": True,
        }
        (output / "manifest.json").write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(f"output_dir={output}")
    finally:
        client.close()


if __name__ == "__main__":
    main()
