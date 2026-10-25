"""把板端定位回放二进制、紧凑地形与真值轨迹传到 LicheeRV Nano 并运行，取回结果 JSON。

用法：python scripts/run_board_localization.py --output build/board-localization-20261024/board-transit-v1 --seconds 10 --vehicles 1
需要目标板可达、known_hosts 已记录其主机键，并可通过 NANO_SSH_PASSWORD（默认 root）登录。
上传目录为 /root/board-localization/<时间戳>，不覆盖既有板端测试数据。

远端返回值参与判定：远端非零退出直接抛出，不会留下看似成功的结果。
上传后逐个核对远端 SHA-256 与本地值，并独立记录远端哈希；下载后再核对结果文件两侧哈希。
--measurements 可把一个预生成的 ToF 量测文件一并上传并校验哈希，让板端只承担估计器负载。

--map 省略时取 simulation/maps/rmuc_2027.json 声明的 terrain_index_file（相对
terrain_triangles_file 的父目录），上传前按 <索引文件名>.manifest.json 核对源与索引的字节数和
FNV-1a 64 指纹，缺索引或不一致时报出离线构建命令。显式 --map 只按给定路径上传，不套用默认地图
的源做核对，便于继续使用实验用紧凑地形。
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
DEFAULT_MAP_CONFIG = ROOT / "simulation/maps/rmuc_2027.json"
DEFAULT_TRAJECTORY = ROOT / "simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl"
TERRAIN_INDEX_BUILD = "python simulation/build_terrain_index.py"
MANIFEST_SUFFIX = ".manifest.json"
MANIFEST_SCHEMA = 1
MANIFEST_BUILDER = "simulation/build_terrain_index.py"
FNV_OFFSET_BASIS = 14695981039346656037
FNV_PRIME = 1099511628211


def fnv1a64_file(path):
    """流式计算 FNV-1a 64，返回固定 16 位小写十六进制。"""
    digest = FNV_OFFSET_BASIS
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            for byte in block:
                digest ^= byte
                digest = (digest * FNV_PRIME) & 0xFFFFFFFFFFFFFFFF
    return "{:016x}".format(digest)


def terrain_paths():
    """地图 JSON 声明的原始网格与预建索引路径；索引相对原始网格的父目录解析。"""
    config = json.loads(DEFAULT_MAP_CONFIG.read_text(encoding="utf-8"))
    raw = (DEFAULT_MAP_CONFIG.parent / config["terrain_triangles_file"]).resolve()
    value = Path(config["terrain_index_file"])
    return raw, (value if value.is_absolute() else raw.parent / value)


def verify_terrain_index(index, raw):
    """按 manifest 核对源与索引的字节数和 FNV-1a 64；任何不一致都抛异常。"""
    if not index.is_file():
        raise RuntimeError("terrain index missing: {}; rebuild with: {}".format(index, TERRAIN_INDEX_BUILD))
    manifest = Path(str(index) + MANIFEST_SUFFIX)
    if not manifest.is_file():
        raise RuntimeError("terrain index manifest missing: {}; rebuild with: {}".format(manifest, TERRAIN_INDEX_BUILD))
    recorded = json.loads(manifest.read_text(encoding="utf-8"))
    if recorded.get("schema") != MANIFEST_SCHEMA or recorded.get("builder") != MANIFEST_BUILDER:
        raise RuntimeError("terrain index manifest unsupported: {}; rebuild with: {}".format(manifest, TERRAIN_INDEX_BUILD))
    for key, path in (("source", raw), ("index", index)):
        entry = recorded.get(key)
        if not isinstance(entry, dict) or entry.get("name") != path.name or \
                entry.get("bytes") != path.stat().st_size or entry.get("fnv1a64") != fnv1a64_file(path):
            raise RuntimeError("terrain {} does not match {}; rebuild with: {}".format(key, manifest, TERRAIN_INDEX_BUILD))


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def run(client, command, timeout=120):
    """执行远端命令并返回 (stdout, stderr, exit_status)。"""
    _stdin, stdout, stderr = client.exec_command(command, timeout=timeout)
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    status = stdout.channel.recv_exit_status()
    return out, err, status


def remote_sha256(client, remote_path):
    """读取远端文件的 SHA-256；命令失败或输出不可解析时抛异常。"""
    out, err, status = run(client, "sha256sum " + remote_path, timeout=60)
    if status != 0:
        raise RuntimeError("remote sha256sum failed for {}: {}".format(remote_path, err.strip()))
    fields = out.split()
    if len(fields) < 2 or len(fields[0]) != 64:
        raise RuntimeError("unexpected sha256sum output for {}: {!r}".format(remote_path, out.strip()))
    return fields[0].lower()


def verify_remote_matches_local(client, remote_path, local_path):
    """核对远端与本地哈希；不一致或远端缺失即失败。"""
    local = sha256(local_path)
    remote = remote_sha256(client, remote_path)
    if local != remote:
        raise RuntimeError(
            "hash mismatch for {}: local {} remote {}".format(remote_path, local, remote))
    return {"local_sha256": local, "remote_sha256": remote}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument("--binary", type=Path, default=DEFAULT_BINARY)
    parser.add_argument("--map", type=Path, default=None,
                        help="紧凑地形 .rmtmap；省略时取地图 JSON 声明的预建索引")
    parser.add_argument("--trajectory", type=Path, default=DEFAULT_TRAJECTORY)
    parser.add_argument("--measurements", type=Path, default=None,
                        help="可选：预生成的 ToF 量测文件，上传后让板端只跑估计器")
    parser.add_argument("--output", type=Path, required=True, help="本地结果目录")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--start", type=float, default=7.0)
    parser.add_argument("--eval-start", type=float, default=3.0)
    parser.add_argument("--tof-hz", type=float, default=15.0)
    parser.add_argument("--vehicles", type=int, default=1)
    parser.add_argument("--paced", default="0")
    parser.add_argument("--password-env", default="NANO_SSH_PASSWORD")
    args = parser.parse_args()

    # 省略 --map 时用地图声明的预建索引，并按 manifest 核对源与索引。
    if args.map is None:
        try:
            raw, args.map = terrain_paths()
        except (OSError, ValueError, KeyError) as error:
            parser.error("cannot resolve the default terrain index ({}); rebuild with: {}".format(
                error, TERRAIN_INDEX_BUILD))
        try:
            verify_terrain_index(args.map, raw)
        except (OSError, ValueError, RuntimeError) as error:
            parser.error(str(error))

    required = [args.binary, args.map, args.trajectory, args.known_hosts]
    if args.measurements is not None:
        required.append(args.measurements)
    for path in required:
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
    if args.measurements is not None:
        manifest["inputs"]["measurements"] = {
            "path": str(args.measurements), "bytes": args.measurements.stat().st_size,
            "sha256": sha256(args.measurements),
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
        out, err, status = run(client, "mkdir -p " + remote_dir + " && uname -m && head -3 /proc/meminfo")
        if status != 0:
            raise RuntimeError("remote directory setup failed: " + err.strip())
        manifest["device"] = out.strip()
        uploads = [(args.binary, "board_localization_replay"),
                   (args.map, "terrain.rmtmap"),
                   (args.trajectory, "truth.jsonl")]
        if args.measurements is not None:
            uploads.append((args.measurements, "measurements.jsonl"))
        sftp = client.open_sftp()
        for local, name in uploads:
            sftp.put(str(local), posixpath.join(remote_dir, name))
            print("uploaded", name, local.stat().st_size)
        sftp.close()

        # 远端哈希独立记录：只有上传内容与本地逐字节一致，后续结果才可追溯到本地输入。
        remote_inputs = {}
        for _local, name in uploads:
            remote_inputs[name] = verify_remote_matches_local(
                client, posixpath.join(remote_dir, name), _local)
        manifest["remote_inputs"] = remote_inputs
        print("verified remote hashes:", json.dumps(remote_inputs, ensure_ascii=False))

        out, err, status = run(client, "chmod +x " + remote_dir + "/board_localization_replay")
        if status != 0:
            raise RuntimeError("remote chmod failed: " + err.strip())
        command_parts = [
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
        ]
        if args.measurements is not None:
            command_parts += ["--measurements", remote_dir + "/measurements.jsonl"]
        command = " ".join(command_parts)
        started = time.time()
        out, err, status = run(client, command, timeout=max(300, int(args.seconds) * 60 + 300))
        manifest["wall_s"] = time.time() - started
        manifest["exit_status"] = status
        manifest["stdout"] = out
        manifest["stderr"] = err
        print("remote exit_status", status, "wall_s", round(manifest["wall_s"], 2))
        if err.strip():
            print("stderr:", err.strip()[:2000])
        if status != 0:
            raise RuntimeError(
                "remote replay exited with status {}: {}".format(status, err.strip()[:2000]))

        local_result = args.output / "result.json"
        sftp = client.open_sftp()
        sftp.get(posixpath.join(remote_dir, "result.json"), str(local_result))
        sftp.close()
        manifest["result_sha256"] = verify_remote_matches_local(
            client, posixpath.join(remote_dir, "result.json"), local_result)
        out, _err, _status = run(client, "free -k | head -2")
        manifest["device_after"] = out.strip()
        result = json.loads(local_result.read_text(encoding="utf-8"))
        manifest["result"] = {
            "map": result.get("map"),
            "memory": result.get("memory"),
            "loop": result.get("loop"),
            "timing": result.get("timing"),
            "measurement": result.get("measurement"),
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
