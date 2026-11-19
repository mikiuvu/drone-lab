"""将算法回放程序和输入上传到 Nano，运行定频负载并保存测量结果。"""
import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shlex
import time

import paramiko

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare_inputs(run, output):
    poses, sources = [], []
    for vehicle in range(4):
        path = run / f"companion_{vehicle}.jsonl"
        accepted = 0
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                row = json.loads(line)
                if row.get("kind") != "visual_pose" or not row.get("accepted"):
                    continue
                poses.append(dict(vehicle=vehicle, **{k: row[k] for k in
                    ("sim_time_us", "x_m", "y_m", "z_m")}))
                accepted += 1
        sources.append(dict(path=str(path), sha256=digest(path), accepted=accepted))
    poses.sort(key=lambda p: (p["sim_time_us"], p["vehicle"]))
    path = output / "poses.json"
    path.write_text(json.dumps(dict(source="Historical Gazebo accepted visual_pose records",
        sources=sources, poses=poses), indent=2), encoding="utf-8")
    return path


def remote_command(client, command, log=None, limit=900):
    _, stdout, stderr = client.exec_command(command)
    channel = stdout.channel
    out, err = bytearray(), bytearray()
    started = time.monotonic()
    while True:
        while channel.recv_ready():
            data = channel.recv(65536)
            out.extend(data)
            if log:
                log.write(data)
                log.flush()
                for line in data.decode("utf-8", "replace").splitlines():
                    if line.startswith("elapsed="):
                        print(line, flush=True)
        while channel.recv_stderr_ready():
            err.extend(channel.recv_stderr(65536))
        if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
            break
        if time.monotonic() - started > limit:
            channel.close()
            raise TimeoutError(f"Remote command exceeded {limit}s")
        time.sleep(.1)
    status = channel.recv_exit_status()
    if status:
        raise RuntimeError(f"Remote exit {status}: {err.decode('utf-8', 'replace')}")
    return out.decode("utf-8", "replace")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=ROOT / "downloads/nano-ram-recovery/known_hosts")
    parser.add_argument("--binary", type=Path, default=ROOT / "build/nano-algorithms/algorithm_load_test")
    parser.add_argument("--run", type=Path, default=ROOT / "simulation/runtime/run_20261010_201647")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--smoke", action="store_true", help="15 秒板端运行校验")
    parser.add_argument("--profile", choices=("camera-5hz", "camera-15hz", "camera-30hz", "sustained-15hz"),
                        action="append", help="指定测试配置，可重复；默认执行四组")
    parser.add_argument("--seconds", type=float, help="覆盖所选配置的持续时间，1–600 秒")
    parser.add_argument("--periodic-async", choices=(0, 1), type=int,
                        help="0 为同步周期搜索，1 为后台搜索；省略时采用程序默认值")
    parser.add_argument("--vision-async", choices=(0, 1), type=int, help="视觉同步/后台处理开关")
    parser.add_argument("--tof-bounded", choices=(0, 1), type=int, help="每轮最多融合一帧 ToF")
    parser.add_argument("--tof-navigation-slot",choices=(0,1),type=int,help="只在导航发布后的槽位启动 ToF 融合")
    parser.add_argument("--vision-branches", choices=("all", "fallback"), help="全部视觉分支或 PnP 失败后绿灯回退")
    args = parser.parse_args()
    if args.seconds is not None and not 1 <= args.seconds <= 600:
        parser.error("--seconds must be between 1 and 600")
    if args.smoke and args.profile:
        parser.error("--smoke and --profile cannot be combined")
    if not args.binary.is_file():
        raise FileNotFoundError("Algorithm binary: " + str(args.binary))
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    output = args.output or ROOT / "logs/nano-algorithm" / stamp
    output.mkdir(parents=True, exist_ok=False)
    poses = prepare_inputs(args.run, output)
    inputs = {"armor.ppm": ROOT / "simulation/runtime/benchmark-armor.ppm",
              "guide.ppm": args.run / "camera/camera_0.ppm",
              "terrain.f32": args.run / "original_base/terrain_fixed.f32", "poses.json": poses,
              "algorithm_load_test": args.binary}
    client = paramiko.SSHClient()
    client.load_host_keys(str(args.known_hosts))
    remote = f"/root/algorithm-load/{stamp}"
    try:
        client.connect(args.host, username="root", password=os.environ.get("NANO_SSH_PASSWORD", "root"),
                       timeout=10, banner_timeout=15, auth_timeout=15)
        client.get_transport().set_keepalive(15)
        inspection = remote_command(client, "uname -a; cat /proc/meminfo; cat /proc/cpuinfo; "
            "cat /proc/sys/kernel/random/boot_id; cat /sys/class/thermal/thermal_zone0/temp")
        (output / "device.txt").write_text(inspection, encoding="utf-8")
        remote_command(client, "mkdir -p " + shlex.quote(remote))
        with client.open_sftp() as sftp:
            for name, path in inputs.items():
                print(f"Uploading {name} ({path.stat().st_size} bytes)", flush=True)
                sftp.put(str(path), remote + "/" + name)
            sftp.chmod(remote + "/algorithm_load_test", 0o755)
        manifest = dict(date=dt.datetime.now().astimezone().isoformat(), host=args.host, remote=remote,
            periodic_async_argument=args.periodic_async,
            vision_async_argument=args.vision_async, tof_bounded_argument=args.tof_bounded,
            tof_navigation_slot_argument=args.tof_navigation_slot,
            vision_branches_argument=args.vision_branches,
            inputs=[dict(name=n, path=str(p), bytes=p.stat().st_size, sha256=digest(p)) for n, p in inputs.items()],
            sources=[dict(path=str(p.relative_to(ROOT)), sha256=digest(p)) for p in
                sorted((ROOT / "simulation/companion").rglob("*.cpp")) +
                sorted((ROOT / "simulation/companion/include").rglob("*.hpp"))])
        build_manifest=args.binary.parent/'build-manifest.json'
        if build_manifest.is_file():
            build=json.loads(build_manifest.read_text(encoding='utf-8'))
            if build.get('binary_sha256')!=digest(args.binary):
                raise ValueError('Build manifest binary hash mismatch: '+str(build_manifest))
            manifest['build']=build
        (output / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        checksums = remote_command(client, "cd " + shlex.quote(remote) + " && sha256sum " +
            " ".join(shlex.quote(n) for n in inputs))
        for line in checksums.splitlines():
            checksum, name = line.split(maxsplit=1)
            if digest(inputs[name.strip()]) != checksum:
                raise RuntimeError("Upload checksum mismatch: " + name)
        profiles = [("smoke-15hz", 15, 15)] if args.smoke else [
            ("camera-5hz", 60, 5), ("camera-15hz", 60, 15),
            ("camera-30hz", 60, 30), ("sustained-15hz", 180, 15)]
        if args.profile:
            profiles = [p for p in profiles if p[0] in args.profile]
        summaries = []
        for name, seconds, camera_hz in profiles:
            seconds = args.seconds if args.seconds is not None else seconds
            print(f"Running {name}: {seconds}s", flush=True)
            command = [remote + "/algorithm_load_test", "--image", remote + "/armor.ppm",
                "--guide-image", remote + "/guide.ppm", "--terrain", remote + "/terrain.f32",
                "--poses", remote + "/poses.json", "--output", remote + "/" + name + ".json",
                "--seconds", str(seconds), "--camera-hz", str(camera_hz), "--tof-hz", "15"]
            if args.periodic_async is not None:
                command += ["--periodic-async", str(args.periodic_async)]
            for key, value in (("--vision-async", args.vision_async), ("--tof-bounded", args.tof_bounded),
                               ("--tof-navigation-slot",args.tof_navigation_slot),
                               ("--vision-branches", args.vision_branches)):
                if value is not None:
                    command += [key, str(value)]
            manifest.setdefault("commands", []).append(dict(profile=name, argv=command))
            (output / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
            with (output / (name + ".log")).open("wb") as log:
                remote_command(client, shlex.join(command), log, seconds + 90)
            with client.open_sftp() as sftp:
                sftp.get(remote + "/" + name + ".json", str(output / (name + ".json")))
            result = json.loads((output / (name + ".json")).read_text(encoding="utf-8"))
            if result["host_arch"] != "riscv64" or result["stopped_early"]:
                raise RuntimeError("Unexpected device architecture or incomplete run")
            summary = {k: result[k] for k in ("elapsed_s", "process_cpu_percent", "peak_rss_kib",
                "skipped_ticks", "deadline_misses", "periodic_model_ready")}
            summary["name"] = name
            summary["achieved_camera_hz"] = result["stages"]["vision_detect_pnp"]["samples"] / result["elapsed_s"]
            summaries.append(summary)
            (output / "summary.json").write_text(json.dumps(summaries, indent=2), encoding="utf-8")
            print(json.dumps(summary), flush=True)
        print("Results: " + str(output), flush=True)
    finally:
        client.close()


if __name__ == "__main__":
    main()
