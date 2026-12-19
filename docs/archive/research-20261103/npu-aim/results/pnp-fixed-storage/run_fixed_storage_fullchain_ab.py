"""Run the fixed-storage PnP implementation A/B on the RV Nano."""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import socket
import statistics
import time
import uuid

import paramiko


REPO = Path(__file__).resolve().parents[4]
DEFAULT_KNOWN_HOSTS = REPO / "downloads/nano-ram-recovery/known_hosts"
EXPECTED_RUNTIME_SHA256 = (
    "805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f"
)
ACTIVE_BENCHMARK_MARKERS = (
    "algorithm_load_test",
    "worker_frame_probe",
    "npu_forward_runner",
)
SCHEDULE = (
    ("control", 1),
    ("candidate", 1),
    ("candidate", 2),
    ("control", 2),
    ("control", 3),
    ("candidate", 3),
)
DEFAULT_CONTROL_BINARY = (
    REPO
    / "work/npu-aim-fps-20261103/pnp-audit/full-pipeline/"
    "build-ab-retry1-20261103T054010/algorithm_load_test.A"
)
DEFAULT_CONTROL_BINARY_SHA256 = (
    "68d960a57db15953aa4bf1eda88200b6987f01607ca5948bead8f84e5f6e7eca"
)
DEFAULT_CANDIDATE_BINARY = (
    REPO
    / "work/npu-aim-fps-20261103/pnp-audit/full-pipeline/"
    "build-ab-retry1-20261103T054010/algorithm_load_test.B"
)
DEFAULT_CANDIDATE_BINARY_SHA256 = (
    "5196e4dcd7d8d02242aa86f486796cc760ac52b42014ce61d9de5361f8e3ffff"
)
DEFAULT_MODEL = (
    REPO
    / "work/npu-aim-fps-20261102/npu-forward-strategy1/build/"
    "infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel"
)
DEFAULT_MODEL_SHA256 = (
    "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a"
)
DEFAULT_CONFIG = (
    REPO / "work/npu-aim-fps-20261102/two-slot-board/performance-r1/npu-c-slots1.json"
)
DEFAULT_FRAMES_DIR = REPO / "work/npu-aim-fps-20261101/fixture"
DEFAULT_POSES = REPO / "work/npu-aim-fps-20261101/fixture/poses.json"
DEFAULT_TERRAIN = (
    REPO / "simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap"
)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def fingerprint(blob: bytes) -> str:
    encoded = base64.b64encode(hashlib.sha256(blob).digest()).decode("ascii")
    return "SHA256:" + encoded.rstrip("=")


def utc_now() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat()


def write_json(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


def run_remote(
    client: paramiko.SSHClient, command: str, timeout_seconds: int = 30
) -> dict[str, object]:
    started = time.monotonic()
    channel = None
    try:
        _stdin, stdout, stderr = client.exec_command(
            command, timeout=timeout_seconds, get_pty=False
        )
        channel = stdout.channel
        channel.settimeout(timeout_seconds)
        output = stdout.read().decode("utf-8", errors="replace")
        error = stderr.read().decode("utf-8", errors="replace")
        exit_status = channel.recv_exit_status()
        timed_out = False
    except socket.timeout:
        output = ""
        error = "remote command timed out"
        exit_status = None
        timed_out = True
        if channel is not None:
            channel.close()
    return {
        "command": command,
        "timeout_seconds": timeout_seconds,
        "timed_out": timed_out,
        "exit_status": exit_status,
        "elapsed_s": time.monotonic() - started,
        "stdout": output,
        "stderr": error,
    }


def active_benchmark_lines(text: str) -> list[str]:
    return [
        line
        for line in text.splitlines()
        if line.strip()
        and any(marker in line for marker in ACTIVE_BENCHMARK_MARKERS)
    ]


def fetch_if_present(
    sftp: paramiko.SFTPClient, remote: str, local: Path
) -> dict[str, object] | None:
    try:
        attributes = sftp.stat(remote)
    except FileNotFoundError:
        return None
    local.parent.mkdir(parents=True, exist_ok=True)
    sftp.get(remote, str(local))
    return {
        "path": str(local),
        "bytes": local.stat().st_size,
        "sha256": sha256_file(local),
        "remote_bytes": attributes.st_size,
        "remote_mtime": attributes.st_mtime,
    }


def terminate_exact_runner(
    client: paramiko.SSHClient, pid_path: str, expected_binary: str
) -> dict[str, object]:
    command = f"""set -u
expected={shlex.quote(expected_binary)}
pid=$(cat {shlex.quote(pid_path)}) || exit 31
case "$pid" in *[!0-9]*|'') exit 32;; esac
if [ ! -d "/proc/$pid" ]; then exit 0; fi
cmdline=$(tr '\\0' ' ' < "/proc/$pid/cmdline") || exit 33
case "$cmdline" in *"$expected"*) ;; *) exit 34;; esac
kill -TERM "$pid" 2>/dev/null || true
i=0
while [ "$i" -lt 5 ]; do
  if ! kill -0 "$pid" 2>/dev/null; then exit 0; fi
  sleep 1
  i=$((i + 1))
done
kill -KILL "$pid" 2>/dev/null || true
exit 0
"""
    return run_remote(client, command, timeout_seconds=10)


def run_managed(
    client: paramiko.SSHClient,
    remote_dir: str,
    label: str,
    binary: str,
    arguments: list[str],
    timeout_seconds: int,
) -> dict[str, object]:
    argv = [
        "env",
        "LD_LIBRARY_PATH=/usr/lib:/usr/bin/lib",
        binary,
        *arguments,
    ]
    remote_result = f"{remote_dir}/{label}.json"
    stdout_path = f"{remote_dir}/{label}.stdout.txt"
    stderr_path = f"{remote_dir}/{label}.stderr.txt"
    pid_path = f"{remote_dir}/{label}.pid"
    exit_path = f"{remote_dir}/{label}.exit"
    command = f"""set -u
cd {shlex.quote(remote_dir)}
rm -f {shlex.quote(pid_path)} {shlex.quote(exit_path)} {shlex.quote(stdout_path)} {shlex.quote(stderr_path)} {shlex.quote(remote_result)}
{shlex.join(argv)} >{shlex.quote(stdout_path)} 2>{shlex.quote(stderr_path)} &
child_pid=$!
printf '%s\\n' "$child_pid" >{shlex.quote(pid_path)}
wait "$child_pid"
rc=$?
printf '%s\\n' "$rc" >{shlex.quote(exit_path)}
exit "$rc"
"""
    started = time.monotonic()
    deadline = started + timeout_seconds
    channel = None
    timed_out = False
    output_parts: list[bytes] = []
    error_parts: list[bytes] = []
    try:
        _stdin, stdout, stderr = client.exec_command(
            command, timeout=timeout_seconds, get_pty=False
        )
        channel = stdout.channel
        while not channel.exit_status_ready():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                timed_out = True
                break
            channel.settimeout(min(0.2, remaining))
            try:
                if channel.recv_ready():
                    output_parts.append(channel.recv(65536))
                if channel.recv_stderr_ready():
                    error_parts.append(channel.recv_stderr(65536))
            except socket.timeout:
                pass
        if not timed_out and channel.exit_status_ready():
            while channel.recv_ready():
                output_parts.append(channel.recv(65536))
            while channel.recv_stderr_ready():
                error_parts.append(channel.recv_stderr(65536))
            exit_status = channel.recv_exit_status()
        else:
            exit_status = None
            if channel is not None:
                channel.close()
    except (socket.timeout, EOFError):
        timed_out = True
        exit_status = None
        if channel is not None:
            channel.close()
    record: dict[str, object] = {
        "label": label,
        "command": shlex.join(argv),
        "timeout_seconds": timeout_seconds,
        "timed_out": timed_out,
        "exit_status": exit_status,
        "elapsed_s": time.monotonic() - started,
        "stdout": b"".join(output_parts).decode("utf-8", errors="replace"),
        "stderr": b"".join(error_parts).decode("utf-8", errors="replace"),
        "remote_result": remote_result,
        "remote_stdout": stdout_path,
        "remote_stderr": stderr_path,
        "remote_pid_file": pid_path,
        "remote_exit_file": exit_path,
    }
    if timed_out:
        record["timeout_termination"] = terminate_exact_runner(
            client, pid_path, binary
        )
    return record


def compact_performance(document: dict[str, object]) -> dict[str, object]:
    npu = document["npu_pipeline"]
    vision = document["vision_pipeline"]
    resources = document["resources"]
    temperature_values = [
        float(value)
        for sample in resources
        for value in sample.get("temperatures_c", {}).values()
    ]
    available_memory = [
        int(sample["available_memory_kib"]) for sample in resources
    ]
    elapsed = float(document["elapsed_s"])
    return {
        "elapsed_s": elapsed,
        "completed_ticks": document["completed_ticks"],
        "skipped_ticks": document["skipped_ticks"],
        "deadline_misses": document["deadline_misses"],
        "stopped_early": document["stopped_early"],
        "worker_submitted": npu["worker_submitted"],
        "worker_completed": npu["worker_completed"],
        "completed_frame_fps": float(npu["worker_completed"]) / elapsed,
        "polled": npu["polled"],
        "polled_fps": float(npu["polled"]) / elapsed,
        "submit_attempted": npu["submit_attempted"],
        "submit_accepted": npu["submit_accepted"],
        "submit_rejected": npu["submit_rejected"],
        "submit_busy": vision["submit_busy"],
        "submit_stopped": vision["submit_stopped"],
        "submit_invalid": vision["submit_invalid"],
        "pending_replaced": npu["pending_replaced"],
        "result_replaced": npu["result_replaced"],
        "stale": npu["stale"],
        "future": npu["future"],
        "failed": npu["failed"],
        "fatal": vision["fatal"],
        "fatal_error": vision["fatal_error"],
        "max_inflight": vision["max_inflight"],
        "max_ready": vision["max_ready"],
        "forward_decode_overlap_samples": vision[
            "forward_decode_overlap_samples"
        ],
        "detected": npu["detected"],
        "detected_without_valid_pnp": npu["detected_without_valid_pnp"],
        "pnp_selector_calls": npu["pnp_selector_calls"],
        "pnp_valid": npu["pnp_valid"],
        "world_projection_calls": npu["world_projection_calls"],
        "world_valid": npu["world_valid"],
        "errors": npu["errors"],
        "error_reasons": npu["error_reasons"],
        "frame_age_ms": vision["frame_age"],
        "stage_ms": npu["stage_ms"],
        "stage_ms_scope": npu["stage_ms_scope"],
        "process_cpu_percent": document["process_cpu_percent"],
        "process_cpu_seconds": document["process_cpu_seconds"],
        "peak_rss_kib": document["peak_rss_kib"],
        "temperature_c": {
            "min": min(temperature_values) if temperature_values else None,
            "max": max(temperature_values) if temperature_values else None,
            "samples": temperature_values,
        },
        "available_memory_kib_min": (
            min(available_memory) if available_memory else None
        ),
        "navigation_intervals": document["navigation_intervals"],
        "tick_completion_lag": document["tick_completion_lag"],
        "outcome_reasons": document["outcome_reasons"],
        "npu_utilization_percent": None,
    }


def semantic_output(document: dict[str, object]) -> dict[str, object]:
    npu = document["npu_pipeline"]
    return {
        "completed_ticks": document["completed_ticks"],
        "skipped_ticks": document["skipped_ticks"],
        "stopped_early": document["stopped_early"],
        "mission_phase_counts": document["mission_phase_counts"],
        "recorded_pose_count": document["recorded_pose_count"],
        "valid_tof_cells": document["valid_tof_cells"],
        "outcome_reasons": document["outcome_reasons"],
        "decoded_candidates": npu["decoded_candidates"],
        "detected": npu["detected"],
        "detected_without_valid_pnp": npu["detected_without_valid_pnp"],
        "pnp_selector_calls": npu["pnp_selector_calls"],
        "pnp_valid": npu["pnp_valid"],
        "pnp_valid_by_class_id": npu["pnp_valid_by_class_id"],
        "world_projection_calls": npu["world_projection_calls"],
        "world_valid": npu["world_valid"],
        "errors": npu["errors"],
        "error_reasons": npu["error_reasons"],
    }


def semantic_sha256(document: dict[str, object]) -> str:
    encoded = json.dumps(
        semantic_output(document),
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def aggregate(runs: list[dict[str, object]]) -> dict[str, object]:

    def spread(key: str) -> dict[str, float]:
        values = [float(run["metrics"][key]) for run in runs]
        return {
            "min": min(values),
            "mean": statistics.fmean(values),
            "max": max(values),
        }

    def stage_spread(stage: str) -> dict[str, object]:
        values = [run["metrics"]["stage_ms"][stage] for run in runs]
        return {
            "mean_of_run_means_ms": statistics.fmean(
                float(item["mean_ms"]) for item in values
            ),
            "p95_range_ms": [
                min(float(item["p95_ms"]) for item in values),
                max(float(item["p95_ms"]) for item in values),
            ],
            "worst_max_ms": max(float(item["max_ms"]) for item in values),
            "samples_total": sum(int(item["samples"]) for item in values),
        }

    def age_spread() -> dict[str, object]:
        values = [run["metrics"]["frame_age_ms"] for run in runs]
        return {
            "mean_of_run_means_ms": statistics.fmean(
                float(item["mean_ms"]) for item in values
            ),
            "p95_range_ms": [
                min(float(item["p95_ms"]) for item in values),
                max(float(item["p95_ms"]) for item in values),
            ],
            "worst_max_ms": max(float(item["max_ms"]) for item in values),
            "samples_total": sum(int(item["samples"]) for item in values),
        }

    return {
        "runs": len(runs),
        "completed_frame_fps": spread("completed_frame_fps"),
        "polled_fps": spread("polled_fps"),
        "process_cpu_percent": spread("process_cpu_percent"),
        "peak_rss_kib": spread("peak_rss_kib"),
        "worker_completed": [
            run["metrics"]["worker_completed"] for run in runs
        ],
        "polled": [run["metrics"]["polled"] for run in runs],
        "pending_replaced": [
            run["metrics"]["pending_replaced"] for run in runs
        ],
        "result_replaced": [
            run["metrics"]["result_replaced"] for run in runs
        ],
        "stale": [run["metrics"]["stale"] for run in runs],
        "future": [run["metrics"]["future"] for run in runs],
        "deadline_misses": [
            run["metrics"]["deadline_misses"] for run in runs
        ],
        "skipped_ticks": [run["metrics"]["skipped_ticks"] for run in runs],
        "stopped_early": [
            run["metrics"]["stopped_early"] for run in runs
        ],
        "temperature_c_max": max(
            run["metrics"]["temperature_c"]["max"] for run in runs
        ),
        "errors": [run["metrics"]["errors"] for run in runs],
        "fatal": [run["metrics"]["fatal"] for run in runs],
        "frame_age_ms": age_spread(),
        "stage_ms": {
            stage: stage_spread(stage)
            for stage in (
                "npu_preprocess_ms",
                "npu_forward_ms",
                "npu_output_copy_ms",
                "npu_decode_ms",
                "npu_pnp_ms",
                "npu_world_ms",
                "frame_compute_ms",
            )
        },
    }


def check_performance_document(
    document: dict[str, object], label: str
) -> None:
    if document.get("stopped_early") is not False:
        raise RuntimeError(f"{label} stopped early")
    backend = document.get("vision_backend")
    backend_name = (
        backend.get("backend") if isinstance(backend, dict) else backend
    )
    if backend_name != "npu":
        raise RuntimeError(f"{label} did not use npu backend")
    if int(document.get("camera_hz", 0)) != 30:
        raise RuntimeError(f"{label} did not record camera_hz=30")
    if int(document.get("tof_hz_each", 0)) != 15:
        raise RuntimeError(f"{label} did not record tof_hz_each=15")
    if float(document.get("requested_duration_s", 0.0)) != 20.0:
        raise RuntimeError(f"{label} did not record requested_duration_s=20")
    frame_input = document["frame_input"]
    if int(frame_input["count"]) != 7 or frame_input["mode"] != "preloaded":
        raise RuntimeError(f"{label} did not use seven preloaded PPM frames")
    npu = document["npu_pipeline"]
    vision = document["vision_pipeline"]
    if int(npu["errors"]) != 0 or int(npu["failed"]) != 0:
        raise RuntimeError(f"{label} recorded NPU errors/failed results")
    if int(vision["fatal"]) != 0:
        raise RuntimeError(f"{label} recorded a fatal pipeline error")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument(
        "--control-binary", type=Path, default=DEFAULT_CONTROL_BINARY
    )
    parser.add_argument(
        "--control-binary-sha256", default=DEFAULT_CONTROL_BINARY_SHA256
    )
    parser.add_argument(
        "--candidate-binary", type=Path, default=DEFAULT_CANDIDATE_BINARY
    )
    parser.add_argument(
        "--candidate-binary-sha256", default=DEFAULT_CANDIDATE_BINARY_SHA256
    )
    parser.add_argument(
        "--model", type=Path, default=DEFAULT_MODEL
    )
    parser.add_argument("--model-sha256", default=DEFAULT_MODEL_SHA256)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--frames-dir", type=Path, default=DEFAULT_FRAMES_DIR)
    parser.add_argument("--poses", type=Path, default=DEFAULT_POSES)
    parser.add_argument("--terrain", type=Path, default=DEFAULT_TERRAIN)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--password-env", default="NANO_SSH_PASSWORD")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    args.output = args.output.resolve()
    if args.output.exists() and any(args.output.iterdir()):
        raise RuntimeError(f"output directory is not empty: {args.output}")
    args.output.mkdir(parents=True, exist_ok=True)

    frames = sorted(args.frames_dir.resolve().glob("*.ppm"))
    if len(frames) != 7:
        raise RuntimeError(f"expected seven PPM frames, got {len(frames)}")

    expected_hashes = {
        "control_binary": args.control_binary_sha256.lower(),
        "candidate_binary": args.candidate_binary_sha256.lower(),
        "model": args.model_sha256.lower(),
    }
    for name, value in expected_hashes.items():
        if re.fullmatch(r"[0-9a-f]{64}", value) is None:
            raise RuntimeError(f"{name} expected SHA-256 is not a full digest")

    paths = {
        "control_binary": args.control_binary.resolve(),
        "candidate_binary": args.candidate_binary.resolve(),
        "model": args.model.resolve(),
        "config": args.config.resolve(),
        "poses": args.poses.resolve(),
        "terrain": args.terrain.resolve(),
        "known_hosts": args.known_hosts.resolve(),
    }
    missing = [str(path) for path in paths.values() if not path.is_file()]
    if missing:
        raise RuntimeError(f"missing inputs: {missing}")

    actual_hashes = {
        name: sha256_file(paths[name]) for name in expected_hashes
    }
    for name, expected in expected_hashes.items():
        if actual_hashes[name] != expected:
            raise RuntimeError(
                f"{name} SHA-256 mismatch: expected {expected}, "
                f"got {actual_hashes[name]}"
            )

    config = json.loads(paths["config"].read_text(encoding="utf-8"))
    npu_config = config["companion"]["vision"]["npu"]
    if int(npu_config.get("pipeline_slots", -1)) != 1:
        raise RuntimeError("config is not pipeline_slots=1")
    if int(npu_config.get("width", 0)) != 640 or int(npu_config.get("height", 0)) != 480:
        raise RuntimeError("config input dimensions are not 640x480")

    stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    session_id = f"{stamp}-{uuid.uuid4().hex[:8]}"
    remote_dir = f"/root/npu-fixed-storage-ab-{session_id}"
    generated_configs: dict[str, Path] = {}
    for case in ("control", "candidate"):
        remote_config = json.loads(json.dumps(config))
        remote_config["companion"]["vision"]["npu"]["model_path"] = (
            f"{remote_dir}/model-c.cvimodel"
        )
        local_config = args.output / f"npu-{case}-slots1.json"
        write_json(local_config, remote_config)
        generated_configs[case] = local_config
    control_shape = json.loads(
        generated_configs["control"].read_text(encoding="utf-8")
    )
    candidate_shape = json.loads(
        generated_configs["candidate"].read_text(encoding="utf-8")
    )
    if control_shape != candidate_shape:
        raise RuntimeError("generated configs differ")

    project_keys = paramiko.HostKeys(str(paths["known_hosts"]))
    lookup = project_keys.lookup(args.host)
    if (
        len(project_keys) != 1
        or lookup is None
        or "ssh-ed25519" not in lookup
    ):
        raise RuntimeError("project known_hosts is not ed25519-only for target")

    receipt: dict[str, object] = {
        "schema": 1,
        "status": "running",
        "started": utc_now(),
        "host": args.host,
        "session_id": session_id,
        "remote_dir": remote_dir,
        "known_hosts": {
            "path": str(paths["known_hosts"]),
            "bytes": paths["known_hosts"].stat().st_size,
            "sha256": sha256_file(paths["known_hosts"]),
        },
        "inputs": {
            **{
                name: {
                    "path": str(paths[name]),
                    "bytes": paths[name].stat().st_size,
                    "sha256": actual_hashes.get(name, sha256_file(paths[name])),
                }
                for name in (
                    "control_binary",
                    "candidate_binary",
                    "model",
                    "config",
                    "poses",
                    "terrain",
                )
            },
            "generated_configs": {
                case: {
                    "path": str(path),
                    "bytes": path.stat().st_size,
                    "sha256": sha256_file(path),
                }
                for case, path in generated_configs.items()
            },
            "frames": [
                {
                    "path": str(frame),
                    "bytes": frame.stat().st_size,
                    "sha256": sha256_file(frame),
                }
                for frame in frames
            ],
        },
        "parameters": {
            "model": "Candidate C strategy1",
            "pipeline_slots": 1,
            "camera_hz": 30,
            "tof_hz": 15,
            "seconds": 20,
            "frames_preload": True,
            "warmup": None,
            "cold_start_note": (
                "Workload construction/model load/frame preload occur before "
                "the 20 s sample clock; the first un-warmed inference and lazy "
                "PnP initialization remain inside each independent process window"
            ),
            "schedule": [
                {"schedule_index": index, "case": case, "run": run}
                for index, (case, run) in enumerate(SCHEDULE, 1)
            ],
            "only_variable": (
                "rm_auto_aim.cpp implementation: control uses the original "
                "source and candidate uses the fixed-storage source"
            ),
            "npu_utilization_percent": None,
        },
        "runs": [],
        "summary": {},
        "cleanup": {},
    }
    receipt_path = args.output / "receipt.json"
    write_json(receipt_path, receipt)
    client: paramiko.SSHClient | None = None
    remote_created = False
    try:
        client = paramiko.SSHClient()
        client.load_host_keys(str(paths["known_hosts"]))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        client.connect(
            args.host,
            username="root",
            password=os.environ.get(args.password_env, "root"),
            timeout=15,
            banner_timeout=15,
            auth_timeout=15,
            allow_agent=False,
            look_for_keys=False,
            disabled_algorithms={
                "keys": [
                    "ssh-rsa",
                    "rsa-sha2-256",
                    "rsa-sha2-512",
                    "ecdsa-sha2-nistp256",
                ]
            },
        )
        transport = client.get_transport()
        if transport is None:
            raise RuntimeError("SSH transport unavailable")
        transport.set_keepalive(15)
        host_key = transport.get_remote_server_key()
        receipt["host_key"] = {
            "type": host_key.get_name(),
            "fingerprint": fingerprint(host_key.asbytes()),
        }

        identity_commands = {
            "uname": "uname -a",
            "os_release": "cat /etc/os-release",
            "runtime_hash": f"sha256sum /usr/bin/lib/libcviruntime.so",
            "video_nodes": "find /dev -maxdepth 1 -name 'video*' -print",
        }
        receipt["identity"] = {
            name: run_remote(client, command, timeout_seconds=30)
            for name, command in identity_commands.items()
        }
        runtime_hash = receipt["identity"]["runtime_hash"]
        if runtime_hash["exit_status"] != 0:
            raise RuntimeError("board runtime hash command failed")
        runtime_text = str(runtime_hash["stdout"]).split()
        if (
            not runtime_text
            or runtime_text[0].lower() != EXPECTED_RUNTIME_SHA256
        ):
            raise RuntimeError("board libcviruntime SHA-256 mismatch")

        preflight = run_remote(client, "ps", timeout_seconds=30)
        receipt["preflight"] = preflight
        if preflight["exit_status"] != 0 or preflight["timed_out"]:
            raise RuntimeError("ps preflight failed")
        preflight_matches = active_benchmark_lines(str(preflight["stdout"]))
        receipt["preflight_matches"] = preflight_matches
        if preflight_matches:
            raise RuntimeError("another benchmark process is active")

        create = run_remote(
            client,
            f"mkdir -m 0700 {shlex.quote(remote_dir)}",
            timeout_seconds=30,
        )
        receipt["create_remote_dir"] = create
        if create["exit_status"] != 0:
            raise RuntimeError("failed to create remote session directory")
        remote_created = True
        frame_dir = f"{remote_dir}/frames"
        frame_create = run_remote(
            client,
            f"mkdir -m 0700 {shlex.quote(frame_dir)}",
            timeout_seconds=30,
        )
        receipt["create_remote_frames"] = frame_create
        if frame_create["exit_status"] != 0:
            raise RuntimeError("failed to create remote frames directory")

        uploads = [
            (paths["control_binary"], "algorithm_load_test.control", True),
            (paths["candidate_binary"], "algorithm_load_test.candidate", True),
            (paths["model"], "model-c.cvimodel", False),
            (generated_configs["control"], "npu-control-slots1.json", False),
            (generated_configs["candidate"], "npu-candidate-slots1.json", False),
            (paths["poses"], "poses.json", False),
            (paths["terrain"], "terrain.sah.rmtmap", False),
            *[
                (frame, f"frames/{frame.name}", False)
                for frame in frames
            ],
        ]
        uploaded: list[dict[str, object]] = []
        with client.open_sftp() as sftp:
            for local, remote_name, executable in uploads:
                remote_path = f"{remote_dir}/{remote_name}"
                sftp.put(str(local), remote_path)
                if executable:
                    sftp.chmod(remote_path, 0o755)
                uploaded.append(
                    {
                        "local": str(local),
                        "remote": remote_path,
                        "local_sha256": sha256_file(local),
                        "bytes": local.stat().st_size,
                        "executable": executable,
                    }
                )
        receipt["uploads"] = uploaded

        remote_names = [row["remote"] for row in uploaded]
        remote_hash = run_remote(
            client,
            "sha256sum " + " ".join(shlex.quote(path) for path in remote_names),
            timeout_seconds=120,
        )
        receipt["remote_hash_check"] = remote_hash
        if remote_hash["exit_status"] != 0:
            raise RuntimeError("remote upload hash command failed")
        remote_hashes = {
            line.split(maxsplit=1)[1]: line.split(maxsplit=1)[0].lower()
            for line in str(remote_hash["stdout"]).splitlines()
            if line.strip()
        }
        for row in uploaded:
            remote_value = remote_hashes.get(row["remote"])
            if remote_value != row["local_sha256"]:
                raise RuntimeError(
                    f"remote SHA mismatch for {row['remote']}"
                )
            row["remote_sha256"] = remote_value
            row["hash_verified"] = True

        for schedule_index, (case, case_run) in enumerate(SCHEDULE, 1):
            label = f"{case}-run-{case_run}"
            binary = f"{remote_dir}/algorithm_load_test.{case}"
            config_name = f"npu-{case}-slots1.json"
            run = run_managed(
                client,
                remote_dir,
                label,
                binary,
                [
                    "--vision-backend",
                    "npu",
                    "--npu-config",
                    f"{remote_dir}/{config_name}",
                    "--frames-dir",
                    frame_dir,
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
                    f"{remote_dir}/{label}.json",
                ],
                timeout_seconds=90,
            )
            record = {
                "schedule_index": schedule_index,
                "case": case,
                "run": case_run,
                **run,
            }
            receipt["runs"].append(record)
            if run["timed_out"] or run["exit_status"] != 0:
                raise RuntimeError(f"{label} did not exit 0")

            local_result = args.output / f"{label}.json"
            with client.open_sftp() as sftp:
                sftp.get(run["remote_result"], str(local_result))
                for remote_name, local_name in (
                    (run["remote_stdout"], f"{label}.stdout.txt"),
                    (run["remote_stderr"], f"{label}.stderr.txt"),
                    (run["remote_pid_file"], f"{label}.pid.txt"),
                    (run["remote_exit_file"], f"{label}.exit.txt"),
                ):
                    fetch_if_present(
                        sftp, remote_name, args.output / local_name
                    )
            document = json.loads(local_result.read_text(encoding="utf-8"))
            check_performance_document(document, label)
            record["result_path"] = str(local_result)
            record["result_sha256"] = sha256_file(local_result)
            record["semantic_output_sha256"] = semantic_sha256(document)
            record["metrics"] = compact_performance(document)
            write_json(receipt_path, receipt)

        grouped: dict[str, list[dict[str, object]]] = {
            "control": [],
            "candidate": [],
        }
        for record in receipt["runs"]:
            grouped[str(record["case"])].append(record)
        receipt["summary"] = {
            case: aggregate(rows) for case, rows in grouped.items()
        }
        semantic_hashes = {
            str(record["semantic_output_sha256"])
            for record in receipt["runs"]
        }
        receipt["output_consistency"] = {
            "semantic_sha256": (
                next(iter(semantic_hashes)) if len(semantic_hashes) == 1 else None
            ),
            "all_runs_equal": len(semantic_hashes) == 1,
            "scope": "mission and PnP/world counts, class counts, ToF/pose counts",
        }
        if len(semantic_hashes) != 1:
            raise RuntimeError("semantic pipeline outputs differ between runs")

        postflight = run_remote(client, "ps", timeout_seconds=30)
        receipt["postflight"] = postflight
        postflight_matches = active_benchmark_lines(str(postflight["stdout"]))
        receipt["postflight_matches"] = postflight_matches
        if (
            postflight["exit_status"] != 0
            or postflight["timed_out"]
            or postflight_matches
        ):
            raise RuntimeError("postflight failed or found an active benchmark")
        receipt["status"] = "complete"
    except Exception as error:
        receipt["status"] = "failed"
        receipt["error"] = f"{type(error).__name__}: {error}"
    finally:
        if client is not None and remote_created:
            cleanup_guard = run_remote(
                client,
                f"test \"$(dirname {shlex.quote(remote_dir)})\" = /root && "
                f"case \"$(basename {shlex.quote(remote_dir)})\" in "
                "npu-fixed-storage-ab-*) exit 0;; *) exit 1;; esac",
                timeout_seconds=30,
            )
            receipt["cleanup_guard"] = cleanup_guard
            if cleanup_guard["exit_status"] == 0:
                receipt["cleanup"] = run_remote(
                    client,
                    f"rm -rf {shlex.quote(remote_dir)}",
                    timeout_seconds=30,
                )
                receipt["cleanup_exists_check"] = run_remote(
                    client,
                    f"test ! -e {shlex.quote(remote_dir)}",
                    timeout_seconds=30,
                )
                if (
                    receipt["cleanup"]["exit_status"] != 0
                    or receipt["cleanup_exists_check"]["exit_status"] != 0
                ):
                    receipt["status"] = "failed"
                    receipt.setdefault(
                        "error", "remote session cleanup did not complete"
                    )
            else:
                receipt["status"] = "failed"
                receipt.setdefault("error", "remote cleanup guard failed")
        if client is not None:
            try:
                final_processes = run_remote(
                    client, "ps", timeout_seconds=30
                )
                receipt["final_process_check"] = final_processes
                receipt["final_process_matches"] = active_benchmark_lines(
                    str(final_processes["stdout"])
                )
                if (
                    final_processes["exit_status"] != 0
                    or final_processes["timed_out"]
                    or receipt["final_process_matches"]
                ):
                    receipt["status"] = "failed"
                    receipt.setdefault(
                        "error",
                        "final process check failed or found an active benchmark",
                    )
            finally:
                client.close()
        receipt["finished"] = utc_now()
        write_json(receipt_path, receipt)
        print(receipt_path)
    return 0 if receipt["status"] == "complete" else 1


if __name__ == "__main__":
    raise SystemExit(main())
