#!/usr/bin/env python3
"""Run the 9x20 s balanced comparison without slot tracing."""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import statistics
import subprocess
import time
import uuid

import paramiko


REPO = Path(r"D:\Robomaster code\drone")
EXPECTED_HEAD = "13265433224f1e7d9b5a2feaf4ff7f83088c2ca3"
HOST = "10.132.85.1"
ROOT = Path(__file__).resolve().parent
DIAG_ROOT = ROOT.parent / "board-diag"
KNOWN_HOSTS = REPO / "downloads/nano-ram-recovery/known_hosts"
BINARY = DIAG_ROOT / "build-cross/algorithm_load_test"
BUILD_CACHE = DIAG_ROOT / "build-cross/CMakeCache.txt"
MODEL = (
    REPO
    / "work/npu-aim-fps-20261102/npu-forward-strategy1/build/"
    "infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel"
)
CONFIG_SOURCE = (
    REPO
    / "work/npu-aim-fps-20261103/pnp-audit/full-pipeline/"
    "session-fixed-storage-20261103T054346/npu-control-slots1.json"
)
FRAME_DIR = REPO / "work/npu-aim-fps-20261101/fixture"
FRAMES = [
    FRAME_DIR / f"frame_{frame:06d}.ppm"
    for frame in (6, 300, 700, 842, 1100, 1400, 1600)
]
POSES = FRAME_DIR / "poses.json"
TERRAIN = REPO / "simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap"
GATE_RECEIPT = (
    DIAG_ROOT / "board-run-20261103T080249-d3510ab0/receipt.json"
)
EXPECTED_BINARY_SHA256 = (
    "fb844253197ccc6223fbea9be8df585700e72474b3ee6bc01ceb15ed2ef08f36"
)
EXPECTED_MODEL_SHA256 = (
    "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a"
)
EXPECTED_CONFIG_SOURCE_SHA256 = (
    "d7bc586d168a317d34ffd084e577de2e3209e45398b225cc036e0a1ae83fc3bf"
)
EXPECTED_KNOWN_HOSTS_SHA256 = (
    "7635cc51f0a6c2ac51a13b875d47369179587d008ea7c931b5f5847dd8b18ea1"
)
RUN_ORDER = ("S", "U", "D", "U", "D", "S", "D", "S", "U")
CONFIG_DEFINITIONS = {
    "S": {"pipeline_slots": 1, "defer_decode_until_next_forward": False},
    "U": {"pipeline_slots": 2, "defer_decode_until_next_forward": False},
    "D": {"pipeline_slots": 2, "defer_decode_until_next_forward": True},
}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def file_record(path: Path) -> dict[str, object]:
    return {
        "path": str(path),
        "bytes": path.stat().st_size,
        "sha256": sha256(path),
    }


def write_json(path: Path, value: object) -> None:
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


def require(condition: bool, message: str) -> None:
    if not condition:
        raise RuntimeError(message)


def git(*arguments: str) -> str:
    result = subprocess.run(
        ["git", "-C", str(REPO), *arguments],
        check=False,
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    require(
        result.returncode == 0,
        f"git {' '.join(arguments)} failed: {result.stderr.strip()}",
    )
    return result.stdout


def run_remote(
    client: paramiko.SSHClient,
    command: str,
    timeout: int = 30,
) -> dict[str, object]:
    started = time.monotonic()
    stdin, stdout, stderr = client.exec_command(command, timeout=timeout)
    stdin.close()
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    status = stdout.channel.recv_exit_status()
    return {
        "command": command,
        "exit_status": status,
        "elapsed_s": time.monotonic() - started,
        "stdout": out,
        "stderr": err,
    }


def require_remote(
    client: paramiko.SSHClient,
    receipt: dict[str, object],
    name: str,
    command: str,
    timeout: int = 30,
) -> dict[str, object]:
    result = run_remote(client, command, timeout)
    receipt["host_commands"][name] = result
    require(
        result["exit_status"] == 0,
        f"{name} failed with exit {result['exit_status']}",
    )
    return result


def process_guard(
    client: paramiko.SSHClient,
    receipt: dict[str, object],
    name: str,
) -> dict[str, object]:
    result = require_remote(client, receipt, name, "ps", timeout=15)
    forbidden = [
        line
        for line in str(result["stdout"]).splitlines()
        if any(
            token in line
            for token in (
                "algorithm_load_test",
                "slot_defer_gate",
                "slot_profile_gate",
            )
        )
    ]
    result["forbidden_processes"] = forbidden
    require(not forbidden, f"{name}: prior algorithm process is still running")
    return result


def upload(
    sftp: paramiko.SFTPClient,
    local_path: Path,
    remote_path: str,
) -> None:
    sftp.put(str(local_path), remote_path)


def download(
    client: paramiko.SSHClient,
    remote_path: str,
    local_path: Path,
) -> dict[str, object]:
    with client.open_sftp() as sftp:
        sftp.get(remote_path, str(local_path))
    return file_record(local_path)


def rescue_remote(
    client: paramiko.SSHClient,
    remote_dir: str,
    rescue_dir: Path,
) -> list[dict[str, object]]:
    rescue_dir.mkdir(parents=True, exist_ok=True)
    rescued = []
    pending = [""]
    with client.open_sftp() as sftp:
        while pending:
            relative = pending.pop()
            remote_parent = (
                remote_dir if not relative else f"{remote_dir}/{relative}"
            )
            for entry in sftp.listdir_attr(remote_parent):
                remote_path = f"{remote_parent}/{entry.filename}"
                local_relative = (
                    entry.filename
                    if not relative
                    else f"{relative}/{entry.filename}"
                )
                local_path = rescue_dir / local_relative
                if entry.st_mode & 0o170000 == 0o040000:
                    local_path.mkdir(parents=True, exist_ok=True)
                    pending.append(local_relative)
                elif entry.st_mode & 0o170000 == 0o100000:
                    local_path.parent.mkdir(parents=True, exist_ok=True)
                    try:
                        sftp.get(remote_path, str(local_path))
                        rescued.append(
                            {
                                "remote": remote_path,
                                "local": str(local_path),
                                "bytes": local_path.stat().st_size,
                                "sha256": sha256(local_path),
                            }
                        )
                    except Exception as error:
                        rescued.append(
                            {
                                "remote": remote_path,
                                "error": f"{type(error).__name__}: {error}",
                            }
                        )
    return rescued


def run_summary(result: dict[str, object]) -> dict[str, object]:
    pipeline = result["vision_pipeline"]
    npu = result["npu_pipeline"]
    temperatures = [
        float(value)
        for sample in result.get("resources", [])
        for value in sample.get("temperatures_c", {}).values()
    ]
    elapsed_s = float(result["elapsed_s"])
    return {
        "elapsed_s": elapsed_s,
        "completed_ticks": result["completed_ticks"],
        "worker_submitted": pipeline["submitted"],
        "worker_completed": pipeline["completed"],
        "worker_completed_fps": float(pipeline["completed"]) / elapsed_s,
        "polled": npu["polled"],
        "polled_fps": float(npu["polled"]) / elapsed_s,
        "process_cpu_percent": result["process_cpu_percent"],
        "peak_rss_kib": result["peak_rss_kib"],
        "frame_age": pipeline["frame_age"],
        "pending_replaced": pipeline["pending_replaced"],
        "result_replaced": pipeline["result_replaced"],
        "stale": pipeline["stale"],
        "failed": pipeline["failed"],
        "fatal": pipeline["fatal"],
        "errors": npu["errors"],
        "error_reasons": npu["error_reasons"],
        "pnp_selector_calls": npu["pnp_selector_calls"],
        "pnp_valid": npu["pnp_valid"],
        "pnp_valid_without_world": npu["pnp_valid_without_world"],
        "world_projection_calls": npu["world_projection_calls"],
        "world_valid": npu["world_valid"],
        "world_invariants": {
            "world_valid_equals_projection_calls": (
                npu["world_valid"] == npu["world_projection_calls"]
            ),
            "pnp_valid_without_world_is_zero": (
                npu["pnp_valid_without_world"] == 0
            ),
            "world_projection_calls_equals_polled": (
                npu["world_projection_calls"] == npu["polled"]
            ),
        },
        "deadline_misses": result.get("deadline_misses"),
        "skipped_ticks": result.get("skipped_ticks"),
        "stopped_early": result.get("stopped_early"),
        "temperature_c_min": min(temperatures) if temperatures else None,
        "temperature_c_max": max(temperatures) if temperatures else None,
        "npu_stage_ms": npu["stage_ms"],
        "stage_ms_scope": npu["stage_ms_scope"],
        "steady_request_subset": None,
        "steady_request_subset_reason": (
            "No per-request records are retained without slot tracing."
        ),
    }


def metric_stats(values: list[float | int | None]) -> dict[str, object]:
    available = [float(value) for value in values if value is not None]
    return {
        "values": available,
        "count": len(available),
        "min": min(available) if available else None,
        "max": max(available) if available else None,
        "mean": statistics.fmean(available) if available else None,
    }


def metric_from_run(run: dict[str, object], path: tuple[str, ...]) -> object:
    value: object = run["summary"]
    for key in path:
        value = value[key]
    return value


def separated(left: dict[str, object], right: dict[str, object]) -> bool | None:
    if None in (left["min"], left["max"], right["min"], right["max"]):
        return None
    return float(left["max"]) < float(right["min"]) or float(
        right["max"]
    ) < float(left["min"])


def summarize_configs(runs: list[dict[str, object]]) -> dict[str, object]:
    result: dict[str, object] = {}
    metric_paths = {
        "worker_completed_fps": ("worker_completed_fps",),
        "polled_fps": ("polled_fps",),
        "process_cpu_percent": ("process_cpu_percent",),
        "peak_rss_kib": ("peak_rss_kib",),
        "frame_age_p95_ms": ("frame_age", "p95_ms"),
        "frame_age_mean_ms": ("frame_age", "mean_ms"),
        "preprocess_mean_ms": ("npu_stage_ms", "npu_preprocess_ms", "mean_ms"),
        "forward_mean_ms": ("npu_stage_ms", "npu_forward_ms", "mean_ms"),
        "decode_mean_ms": ("npu_stage_ms", "npu_decode_ms", "mean_ms"),
        "pnp_mean_ms": ("npu_stage_ms", "npu_pnp_ms", "mean_ms"),
        "world_mean_ms": ("npu_stage_ms", "npu_world_ms", "mean_ms"),
        "temperature_c_min": ("temperature_c_min",),
        "temperature_c_max": ("temperature_c_max",),
    }
    for config in CONFIG_DEFINITIONS:
        selected = [run for run in runs if run["config"] == config]
        result[config] = {
            "runs": selected,
            "metrics": {
                name: metric_stats(
                    [metric_from_run(run, path) for run in selected]
                )
                for name, path in metric_paths.items()
            },
        }

    comparisons = {}
    for left, right in (("S", "U"), ("U", "D"), ("S", "D")):
        comparisons[f"{left}_vs_{right}"] = {
            metric: {
                "left": result[left]["metrics"][metric],
                "right": result[right]["metrics"][metric],
                "ranges_separated": separated(
                    result[left]["metrics"][metric],
                    result[right]["metrics"][metric],
                ),
            }
            for metric in (
                "worker_completed_fps",
                "polled_fps",
                "frame_age_p95_ms",
                "process_cpu_percent",
            )
        }
    result["comparisons"] = comparisons
    return result


def build_manifest(run_dir: Path) -> dict[str, object]:
    manifest_path = run_dir / "SHA256SUMS"
    paths = sorted(
        path
        for path in run_dir.rglob("*")
        if path.is_file() and path != manifest_path
    )
    manifest_path.write_text(
        "\n".join(
            f"{sha256(path)}  {path.relative_to(run_dir).as_posix()}"
            for path in paths
        )
        + "\n",
        encoding="utf-8",
    )
    mismatches = []
    for line in manifest_path.read_text(encoding="utf-8").splitlines():
        expected, relative = line.split("  ", 1)
        actual = sha256(run_dir / relative)
        if actual != expected:
            mismatches.append(
                {
                    "path": relative,
                    "expected": expected,
                    "actual": actual,
                }
            )
    require(not mismatches, "manifest verification failed")
    return {
        "path": str(manifest_path),
        "sha256": sha256(manifest_path),
        "entries": len(paths),
        "mismatches": mismatches,
    }


def build_protection() -> dict[str, object]:
    protection_source = json.loads(
        (ROOT.parent / "protection.json").read_text(encoding="utf-8")
    )
    dirty_rows = []
    for row in protection_source["dirty_hashes"]:
        actual = sha256(REPO / row["path"])
        dirty_rows.append(
            {
                "path": row["path"],
                "expected": row["expected"],
                "actual": actual,
                "match": actual == row["expected"],
            }
        )
    staged = [
        line
        for line in git("diff", "--cached", "--name-only").splitlines()
        if line
    ]
    npu_paths = [
        "simulation/companion/src/npu_vision.cpp",
        "simulation/companion/src/vision_worker.cpp",
        "simulation/research/npu_armor_decode.cpp",
    ]
    npu_existing = [path for path in npu_paths if (REPO / path).exists()]
    diff_result = subprocess.run(
        ["git", "-C", str(REPO), "diff", "--quiet", "HEAD", "--", *npu_existing],
        check=False,
    )
    require(diff_result.returncode in (0, 1), "git diff failed")
    return {
        "head": git("rev-parse", "HEAD").strip(),
        "index_count": len(staged),
        "dirty_hash_matches": sum(row["match"] for row in dirty_rows),
        "dirty_hash_total": len(dirty_rows),
        "dirty_hashes": dirty_rows,
        "npu_source_diff": diff_result.returncode == 1,
        "npu_paths_checked": npu_existing,
        "standard_binary_sha256": protection_source["standard_binary_sha256"],
    }


def validate_preflight() -> tuple[dict[str, object], dict[str, object]]:
    require((REPO / ".git").exists(), "repository root is not a Git checkout")
    require(
        (REPO / "simulation/companion/CMakeLists.txt").is_file(),
        "repository root is incomplete",
    )
    head = git("rev-parse", "HEAD").strip()
    require(head == EXPECTED_HEAD, f"unexpected HEAD {head}")
    inputs = {
        "binary": BINARY,
        "model": MODEL,
        "config_source": CONFIG_SOURCE,
        "known_hosts": KNOWN_HOSTS,
        "poses": POSES,
        "terrain": TERRAIN,
        "gate_receipt": GATE_RECEIPT,
        "build_cache": BUILD_CACHE,
        **{path.stem: path for path in FRAMES},
    }
    missing = [str(path) for path in inputs.values() if not path.is_file()]
    require(not missing, "missing inputs: " + ", ".join(missing))
    require(sha256(BINARY) == EXPECTED_BINARY_SHA256, "binary SHA mismatch")
    require(sha256(MODEL) == EXPECTED_MODEL_SHA256, "model SHA mismatch")
    require(
        sha256(CONFIG_SOURCE) == EXPECTED_CONFIG_SOURCE_SHA256,
        "config source SHA mismatch",
    )
    require(
        sha256(KNOWN_HOSTS) == EXPECTED_KNOWN_HOSTS_SHA256,
        "known_hosts SHA mismatch",
    )
    cache = BUILD_CACHE.read_text(encoding="utf-8")
    for setting in (
        "CMAKE_BUILD_TYPE:STRING=Release",
        "CMAKE_CXX_FLAGS_RELEASE:STRING=-O3 -DNDEBUG",
        "COMPANION_DEFER_PROTOTYPE_TESTS:BOOL=OFF",
        "COMPANION_WITH_CVI_NPU:BOOL=ON",
        "NPU_ARMOR_DECODE_C906_RVV07:BOOL=ON",
    ):
        require(setting in cache, f"build setting absent: {setting}")
    gate_receipt = json.loads(GATE_RECEIPT.read_text(encoding="utf-8"))
    require(gate_receipt["status"] == "complete", "gate receipt incomplete")
    require(
        gate_receipt["inputs"]["load_binary"]["sha256"] == EXPECTED_BINARY_SHA256,
        "gate used a different algorithm_load_test",
    )
    return (
        {
            "repo_root": str(REPO),
            "head": head,
            "inputs": {
                name: file_record(path) for name, path in inputs.items()
            },
            "build_settings": {
                "build_type": "Release",
                "release_flags": "-O3 -DNDEBUG",
                "test_hooks": "OFF",
                "cvi_npu": "ON",
                "rvv07": "ON",
            },
            "gate_binary_match": True,
            "strict_known_hosts": True,
        },
        gate_receipt,
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--preflight-only", action="store_true")
    args = parser.parse_args()

    preflight, gate_receipt = validate_preflight()
    protection_before = build_protection()
    require(protection_before["index_count"] == 0, "Git index is not empty")
    require(
        protection_before["dirty_hash_matches"]
        == protection_before["dirty_hash_total"],
        "user dirty hash mismatch",
    )
    require(
        not protection_before["npu_source_diff"],
        "production NPU source differs",
    )
    if args.preflight_only:
        print(
            json.dumps(
                {
                    "preflight": preflight,
                    "protection": {
                        "head": protection_before["head"],
                        "index_count": protection_before["index_count"],
                        "dirty_hash_matches": protection_before[
                            "dirty_hash_matches"
                        ],
                        "dirty_hash_total": protection_before[
                            "dirty_hash_total"
                        ],
                        "npu_source_diff": protection_before[
                            "npu_source_diff"
                        ],
                    },
                },
                ensure_ascii=False,
                indent=2,
            ),
            flush=True,
        )
        return 0

    stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    session = f"{stamp}-{uuid.uuid4().hex[:8]}"
    output = ROOT / f"formal-run-{session}"
    output.mkdir(parents=True)
    shutil.copyfile(Path(__file__).resolve(), output / Path(__file__).name)
    remote_dir = f"/root/npu-defer-formal-{session}"
    receipt_path = output / "receipt.json"

    source_config = json.loads(CONFIG_SOURCE.read_text(encoding="utf-8"))
    configs = {}
    for name, settings in CONFIG_DEFINITIONS.items():
        document = json.loads(json.dumps(source_config))
        npu = document["companion"]["vision"]["npu"]
        npu["model_path"] = f"{remote_dir}/model-c.cvimodel"
        npu["pipeline_slots"] = settings["pipeline_slots"]
        npu["defer_decode_until_next_forward"] = settings[
            "defer_decode_until_next_forward"
        ]
        path = output / f"config-{name}.json"
        write_json(path, document)
        configs[name] = path

    receipt: dict[str, object] = {
        "schema": "npu-defer-formal-balanced/v1",
        "status": "running",
        "session": session,
        "started": dt.datetime.now().astimezone().isoformat(),
        "host": HOST,
        "remote_dir": remote_dir,
        "preflight": preflight,
        "configs": {
            name: {
                **file_record(path),
                **CONFIG_DEFINITIONS[name],
            }
            for name, path in configs.items()
        },
        "run_order": list(RUN_ORDER),
        "balanced_positions": {
            config: [
                index
                for index, value in enumerate(RUN_ORDER, 1)
                if value == config
            ]
            for config in CONFIG_DEFINITIONS
        },
        "trace_disabled": True,
        "host_commands": {},
        "runs": [],
        "cleanup": {},
    }
    write_json(receipt_path, receipt)

    client: paramiko.SSHClient | None = None
    remote_created = False
    complete = False
    failure: Exception | None = None
    try:
        client = paramiko.SSHClient()
        client.load_host_keys(str(KNOWN_HOSTS))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        client.connect(
            HOST,
            username="root",
            password=os.environ.get("NANO_SSH_PASSWORD", "root"),
            timeout=15,
        )

        require_remote(
            client,
            receipt,
            "identity",
            "uname -a",
            timeout=15,
        )
        require_remote(
            client,
            receipt,
            "boot_id",
            "cat /proc/sys/kernel/random/boot_id",
            timeout=15,
        )
        require_remote(
            client,
            receipt,
            "cpu_online",
            "cat /sys/devices/system/cpu/online",
            timeout=15,
        )
        require_remote(
            client,
            receipt,
            "runtime_sha",
            "sha256sum /usr/bin/lib/libcviruntime.so",
            timeout=15,
        )
        process_guard(client, receipt, "ps_pre")
        require_remote(
            client,
            receipt,
            "temperature_pre",
            "cat /sys/class/thermal/thermal_zone0/temp",
            timeout=15,
        )

        require_remote(
            client,
            receipt,
            "create_remote",
            f"mkdir -p {shlex.quote(remote_dir + '/frames')}",
            timeout=15,
        )
        remote_created = True

        uploads = [
            (BINARY, f"{remote_dir}/algorithm_load_test"),
            (MODEL, f"{remote_dir}/model-c.cvimodel"),
            (POSES, f"{remote_dir}/poses.json"),
            (TERRAIN, f"{remote_dir}/terrain.sah.rmtmap"),
            *[
                (path, f"{remote_dir}/frames/{path.name}")
                for path in FRAMES
            ],
            *[
                (path, f"{remote_dir}/{path.name}")
                for path in configs.values()
            ],
        ]
        with client.open_sftp() as sftp:
            for local_path, remote_path in uploads:
                upload(sftp, local_path, remote_path)

        remote_files = [remote_path for _, remote_path in uploads]
        uploaded = require_remote(
            client,
            receipt,
            "upload_sha256",
            "sha256sum " + " ".join(shlex.quote(path) for path in remote_files),
            timeout=30,
        )
        remote_hashes = {
            line.split(None, 1)[1]: line.split(None, 1)[0]
            for line in str(uploaded["stdout"]).splitlines()
            if line.strip()
        }
        for local_path, remote_path in uploads:
            require(
                remote_hashes.get(remote_path) == sha256(local_path),
                f"remote upload SHA mismatch: {remote_path}",
            )
        remote_binary = f"{remote_dir}/algorithm_load_test"
        with client.open_sftp() as sftp:
            sftp.chmod(remote_binary, 0o700)
            remote_mode = sftp.stat(remote_binary).st_mode & 0o777
        require(remote_mode == 0o700, f"remote binary mode is {remote_mode:o}")
        receipt["remote_binary_mode"] = oct(remote_mode)
        write_json(receipt_path, receipt)

        for ordinal, config_name in enumerate(RUN_ORDER, 1):
            label = f"run-{ordinal:02d}-{config_name}"
            result_name = f"{label}.json"
            stdout_name = f"{label}.stdout.txt"
            stderr_name = f"{label}.stderr.txt"
            remote_result = f"{remote_dir}/{result_name}"
            remote_stdout = f"{remote_dir}/{stdout_name}"
            remote_stderr = f"{remote_dir}/{stderr_name}"
            remote_config = f"{remote_dir}/config-{config_name}.json"
            arguments = [
                remote_binary,
                "--vision-backend",
                "npu",
                "--npu-config",
                remote_config,
                "--frames-dir",
                f"{remote_dir}/frames",
                "--frames-preload",
                "1",
                "--terrain",
                f"{remote_dir}/terrain.sah.rmtmap",
                "--poses",
                f"{remote_dir}/poses.json",
                "--mode",
                "paced",
                "--camera-hz",
                "30",
                "--tof-hz",
                "15",
                "--seconds",
                "20",
                "--output",
                remote_result,
            ]
            command = "\n".join(
                [
                    "unset NPU_SLOT_TRACE_PATH",
                    "export LD_LIBRARY_PATH=/usr/lib:/usr/bin/lib",
                    (
                        "exec "
                        + " ".join(shlex.quote(value) for value in arguments)
                        + f" >{shlex.quote(remote_stdout)}"
                        + f" 2>{shlex.quote(remote_stderr)}"
                    ),
                ]
            )
            started = dt.datetime.now().astimezone().isoformat()
            run = run_remote(client, command, timeout=60)
            run_record = {
                "ordinal": ordinal,
                "config": config_name,
                "started": started,
                "finished": dt.datetime.now().astimezone().isoformat(),
                "execution": run,
            }
            receipt["runs"].append(run_record)
            write_json(receipt_path, receipt)
            require(
                run["exit_status"] == 0,
                f"{label} failed with exit {run['exit_status']}",
            )

            downloads = [
                (remote_result, output / result_name),
                (remote_stdout, output / stdout_name),
                (remote_stderr, output / stderr_name),
            ]
            run_record["files"] = {}
            for remote_path, local_path in downloads:
                run_record["files"][local_path.name] = download(
                    client,
                    remote_path,
                    local_path,
                )
            result = json.loads((output / result_name).read_text(encoding="utf-8"))
            run_record["summary"] = run_summary(result)
            process_guard(
                client,
                receipt,
                f"ps_after_{ordinal:02d}",
            )
            require_remote(
                client,
                receipt,
                f"temperature_after_{ordinal:02d}",
                "cat /sys/class/thermal/thermal_zone0/temp",
                timeout=15,
            )
            write_json(receipt_path, receipt)
            print(
                json.dumps(
                    {
                        "run": label,
                        "exit_status": run["exit_status"],
                        "worker_completed_fps": run_record["summary"][
                            "worker_completed_fps"
                        ],
                        "polled_fps": run_record["summary"]["polled_fps"],
                        "frame_age_p95_ms": run_record["summary"]["frame_age"][
                            "p95_ms"
                        ],
                        "process_cpu_percent": run_record["summary"][
                            "process_cpu_percent"
                        ],
                    },
                    ensure_ascii=False,
                ),
                flush=True,
            )

        process_guard(client, receipt, "ps_post")
        require_remote(
            client,
            receipt,
            "temperature_post",
            "cat /sys/class/thermal/thermal_zone0/temp",
            timeout=15,
        )
        receipt["status"] = "complete"
        complete = True
    except Exception as error:
        receipt["status"] = "failed"
        receipt["error"] = f"{type(error).__name__}: {error}"
        failure = error
    finally:
        if client is not None and remote_created:
            if complete:
                try:
                    receipt["cleanup"] = run_remote(
                        client,
                        f"rm -rf {shlex.quote(remote_dir)}",
                        timeout=30,
                    )
                except Exception as error:
                    receipt["cleanup"] = {
                        "exit_status": None,
                        "error": f"{type(error).__name__}: {error}",
                    }
            else:
                receipt["remote_retained"] = remote_dir
                try:
                    receipt["rescue"] = rescue_remote(
                        client,
                        remote_dir,
                        output / "remote-rescue",
                    )
                except Exception as error:
                    receipt["rescue_error"] = (
                        f"{type(error).__name__}: {error}"
                    )
        receipt["finished"] = dt.datetime.now().astimezone().isoformat()

        if complete:
            configs_summary = summarize_configs(receipt["runs"])
            summary = {
                "schema": "npu-defer-formal-summary/v1",
                "status": receipt["status"],
                "session": session,
                "run_order": list(RUN_ORDER),
                "balanced_positions": receipt["balanced_positions"],
                "configs": configs_summary,
                "gate_reference": {
                    "receipt": file_record(GATE_RECEIPT),
                    "binary_sha256": EXPECTED_BINARY_SHA256,
                    "semantic_mismatches": {
                        "defer_false": 0,
                        "defer_true": 0,
                    },
                    "projected_sha256": gate_receipt["gate"][
                        "defer_true"
                    ]["semantic_gate"]["projected_sha256"],
                },
                "protection": build_protection(),
                "trace_disabled": True,
                "steady_request_subset": {
                    "available": False,
                    "reason": "No per-request records are retained without slot tracing.",
                },
            }
            write_json(output / "summary.json", summary)
            write_json(output / "protection.json", summary["protection"])
        else:
            write_json(output / "protection.json", build_protection())

        write_json(receipt_path, receipt)
        if client is not None:
            client.close()

    manifest = build_manifest(output)
    print(
        json.dumps(
            {
                "status": receipt["status"],
                "output": str(output),
                "manifest": manifest,
            },
            ensure_ascii=False,
            indent=2,
        ),
        flush=True,
    )
    if failure is not None:
        print(f"{type(failure).__name__}: {failure}", flush=True)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
