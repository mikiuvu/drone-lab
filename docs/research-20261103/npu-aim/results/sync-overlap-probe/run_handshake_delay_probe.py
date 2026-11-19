from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import posixpath
import shlex
import stat as stat_module
import statistics
import subprocess
import time
from typing import Any

import paramiko


REPO = Path(__file__).resolve().parents[4]
PROBE_ROOT = REPO / "work/npu-aim-fps-20261103/sync-overlap-probe"
INPUT_ROOT = REPO / "work/npu-aim-fps-20261103/async-prep-probe/inputs"
MOCK_SOURCE = (
    REPO / "work/npu-aim-fps-20261103/async-prep-probe/src/mock_cviruntime.cpp"
)
MODEL = (
    REPO
    / "work/npu-aim-fps-20261102/npu-forward-strategy1/build/"
    "infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel"
)
MODEL_SHA = "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a"
HEADER = REPO / "build/npu-handoff/tpumlir/include/cviruntime.h"
HEADER_SHA = "2de3d90c64b0e450ddbd7a9b78f0c322dee53d55734e9881c2ffe78eabe9aef1"
RUNTIME_SHA = "805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f"
KNOWN_HOSTS = REPO / "downloads/nano-ram-recovery/known_hosts"
HOST = "10.132.85.1"
HOST_KEY_FINGERPRINT = "SHA256:SlxnDOeQoFunLSOMW9tch6nRiAfVplHvDZpmRXuMOfQ"
CROSS = (
    "/home/devcontainers/.local/share/drone-lab-toolchain/gcc/"
    "riscv64-linux-musl-x86_64/bin/riscv64-unknown-linux-musl-g++"
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def record(path: Path) -> dict[str, Any]:
    return {
        "path": str(path),
        "bytes": path.stat().st_size,
        "sha256": sha256(path),
    }


def wsl_path(path: Path) -> str:
    text = str(path.resolve())
    if len(text) >= 2 and text[1] == ":":
        return f"/mnt/{text[0].lower()}{text[2:].replace(chr(92), '/')}"
    return text.replace("\\", "/")


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(value, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def run_local(
    argv: list[str], cwd: Path, timeout: int = 180
) -> dict[str, Any]:
    begin = time.monotonic()
    result = subprocess.run(
        argv,
        cwd=cwd,
        text=True,
        encoding="utf-8",
        errors="replace",
        capture_output=True,
        timeout=timeout,
    )
    return {
        "argv": argv,
        "exit_status": result.returncode,
        "elapsed_s": time.monotonic() - begin,
        "stdout": result.stdout,
        "stderr": result.stderr,
    }


def wsl(argv: list[str], cwd: Path, timeout: int = 180) -> dict[str, Any]:
    return run_local(
        ["wsl.exe", "-d", "Ubuntu-22.04", "--exec", *argv], cwd, timeout
    )


def save_command(run_dir: Path, name: str, result: dict[str, Any]) -> None:
    (run_dir / f"{name}.stdout.txt").write_text(
        result["stdout"], encoding="utf-8"
    )
    (run_dir / f"{name}.stderr.txt").write_text(
        result["stderr"], encoding="utf-8"
    )
    (run_dir / f"{name}.exit.txt").write_text(
        f"{result['exit_status']}\n", encoding="utf-8"
    )


def remote(
    client: paramiko.SSHClient, command: str, timeout: int = 30
) -> dict[str, Any]:
    begin = time.monotonic()
    _, stdout, stderr = client.exec_command(command, timeout=timeout)
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    status = stdout.channel.recv_exit_status()
    return {
        "command": command,
        "exit_status": status,
        "elapsed_s": time.monotonic() - begin,
        "stdout": out,
        "stderr": err,
    }


def require_command(result: dict[str, Any]) -> None:
    if result["exit_status"] != 0:
        raise RuntimeError(
            f"remote command failed ({result['exit_status']}): "
            f"{result['command']}\n{result['stderr']}"
        )


def connect() -> paramiko.SSHClient:
    known = paramiko.HostKeys(str(KNOWN_HOSTS))
    if len(known) != 1 or HOST not in known:
        raise RuntimeError("project known_hosts is not the expected single host")
    expected = known[HOST].get("ssh-ed25519")
    if expected is None or expected.fingerprint != HOST_KEY_FINGERPRINT:
        raise RuntimeError("project host key fingerprint mismatch")
    client = paramiko.SSHClient()
    client.load_host_keys(str(KNOWN_HOSTS))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    client.connect(
        HOST,
        username="root",
        password=os.environ.get("NANO_SSH_PASSWORD", "root"),
        timeout=15,
    )
    transport = client.get_transport()
    if transport is None:
        raise RuntimeError("SSH transport unavailable")
    transport.set_keepalive(15)
    actual = transport.get_remote_server_key().fingerprint
    if actual != HOST_KEY_FINGERPRINT:
        client.close()
        raise RuntimeError(f"connected host key mismatch: {actual}")
    return client


def median(values: list[float]) -> float:
    return statistics.median(values)


def summarize(run_dir: Path) -> dict[str, Any]:
    frames_path = run_dir / "downloaded/frames.csv"
    cycles_path = run_dir / "downloaded/cycles.csv"
    with frames_path.open(newline="", encoding="utf-8") as stream:
        frames = list(csv.DictReader(stream))
    with cycles_path.open(newline="", encoding="utf-8") as stream:
        cycles = list(csv.DictReader(stream))

    if len(cycles) != 4:
        raise RuntimeError(f"expected 4 cycles, got {len(cycles)}")
    if len(frames) != 640:
        raise RuntimeError(f"expected 640 measured frames, got {len(frames)}")
    if [row["order_label"] for row in cycles] != ["A", "B", "B", "A"]:
        raise RuntimeError("unexpected cycle order")
    if [row["mode"] for row in cycles] != [
        "serial",
        "overlap",
        "overlap",
        "serial",
    ]:
        raise RuntimeError("unexpected mode order")

    input_mismatch = sum(int(row["input_mismatch_bytes"]) for row in frames)
    output_mismatch = sum(int(row["output_mismatch_bytes"]) for row in frames)
    output_nonfinite = sum(int(row["output_nonfinite"]) for row in frames)
    forward_failures = sum(int(row["forward_rc"]) != 0 for row in frames)
    worker_exceptions = sum(int(row["worker_exception"]) for row in frames)
    final_drain_frames = sum(int(row["final_drain"]) for row in frames)
    overlap_frames = [row for row in frames if row["mode"] == "overlap"]
    overlap_timestamp_failures = sum(
        not (
            int(row["worker_signal_mono_ns"]) > 0
            and int(row["worker_forward_start_mono_ns"])
            >= int(row["worker_signal_mono_ns"])
            and int(row["worker_forward_end_mono_ns"])
            >= int(row["worker_forward_start_mono_ns"])
        )
        for row in overlap_frames
    )
    next_prepare_timestamp_failures = sum(
        row["next_case_id"] != ""
        and not (
            int(row["next_prepare_start_mono_ns"]) > 0
            and int(row["next_prepare_end_mono_ns"])
            >= int(row["next_prepare_start_mono_ns"])
        )
        for row in overlap_frames
    )
    serial_copy_frames = sum(
        float(row["next_copy_wall_ms"]) > 0.0
        for row in frames
        if row["mode"] == "serial"
    )
    overlap_copy_frames = sum(
        float(row["next_copy_wall_ms"]) > 0.0
        for row in frames
        if row["mode"] == "overlap"
    )
    overlap_thread_start_frames = sum(
        float(row["thread_start_wall_ms"]) > 0.0
        for row in frames
        if row["mode"] == "overlap"
    )
    overlap_handoff_delay_frames = sum(
        float(row["handoff_delay_wall_ms"]) >= 1.0
        for row in frames
        if row["mode"] == "overlap"
    )
    case_counts: dict[str, int] = {}
    for row in frames:
        case_counts[row["case_id"]] = case_counts.get(row["case_id"], 0) + 1
    if set(case_counts.values()) != {80} or len(case_counts) != 8:
        raise RuntimeError(f"unexpected case distribution: {case_counts}")

    by_mode: dict[str, Any] = {}
    for mode in ("serial", "overlap"):
        mode_cycles = [row for row in cycles if row["mode"] == mode]
        walls = [float(row["cycle_wall_ms"]) for row in mode_cycles]
        cpu = [float(row["cycle_process_cpu_ms"]) for row in mode_cycles]
        by_mode[mode] = {
            "cycle_wall_ms": walls,
            "cycle_wall_mean_ms": statistics.mean(walls),
            "cycle_wall_median_ms": median(walls),
            "cycle_wall_min_ms": min(walls),
            "cycle_wall_max_ms": max(walls),
            "cycle_process_cpu_ms": cpu,
            "cycle_process_cpu_mean_ms": statistics.mean(cpu),
            "cycle_process_cpu_median_ms": median(cpu),
            "cycle_process_cpu_min_ms": min(cpu),
            "cycle_process_cpu_max_ms": max(cpu),
            "frames": sum(int(row["total_frames"]) for row in mode_cycles),
        }

    gate_pass = (
        input_mismatch == 0
        and output_mismatch == 0
        and output_nonfinite == 0
        and forward_failures == 0
        and worker_exceptions == 0
        and final_drain_frames == 4
        and serial_copy_frames == 0
        and overlap_copy_frames == 318
        and overlap_thread_start_frames == 320
        and overlap_handoff_delay_frames == 320
        and overlap_timestamp_failures == 0
        and next_prepare_timestamp_failures == 0
        and all(row["strict_pass"] == "1" for row in cycles)
    )
    summary = {
        "cycle_count": len(cycles),
        "frame_rows": len(frames),
        "cycles": cycles,
        "case_counts": case_counts,
        "input_mismatch_bytes": input_mismatch,
        "output_mismatch_bytes": output_mismatch,
        "output_nonfinite": output_nonfinite,
        "forward_rc_failures": forward_failures,
        "worker_exception_failures": worker_exceptions,
        "final_drain_frames": final_drain_frames,
        "serial_private_copy_frames": serial_copy_frames,
        "overlap_private_copy_frames": overlap_copy_frames,
        "overlap_thread_start_frames": overlap_thread_start_frames,
        "overlap_handoff_delay_frames": overlap_handoff_delay_frames,
        "overlap_timestamp_failures": overlap_timestamp_failures,
        "next_prepare_timestamp_failures": next_prepare_timestamp_failures,
        "gate_pass": gate_pass,
        "by_mode": by_mode,
        "overlap_minus_serial_wall_mean_ms": (
            by_mode["overlap"]["cycle_wall_mean_ms"]
            - by_mode["serial"]["cycle_wall_mean_ms"]
        ),
        "overlap_minus_serial_cpu_mean_ms": (
            by_mode["overlap"]["cycle_process_cpu_mean_ms"]
            - by_mode["serial"]["cycle_process_cpu_mean_ms"]
        ),
        "candidate_net_benefit": (
            by_mode["overlap"]["cycle_wall_mean_ms"]
            < by_mode["serial"]["cycle_wall_mean_ms"]
        ),
        "actual_overlap_total_ms_by_cycle": [
            float(row["actual_overlap_total_ms"]) for row in cycles
        ],
        "actual_overlap_positive_frames_by_cycle": [
            int(row["overlap_positive_frames"]) for row in cycles
        ],
        "handoff_delay_total_ms_by_cycle": [
            float(row["handoff_delay_total_ms"]) for row in cycles
        ],
        "usage_scope": (
            "Single-cycle pipeline cost with RGB fixtures preloaded, goldens "
            "outside timing, worker-ready handshake and fixed 1 ms blocking "
            "handoff inside timing; not end-to-end visual FPS."
        ),
    }
    write_json(run_dir / "summary.json", summary)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", type=Path)
    args = parser.parse_args()

    input_manifest_path = INPUT_ROOT / "manifest.json"
    input_manifest = json.loads(
        input_manifest_path.read_text(encoding="utf-8")
    )
    if len(input_manifest["cases"]) != 8:
        raise RuntimeError("input manifest does not contain 8 cases")
    for item in input_manifest["cases"]:
        derived = REPO / item["derived"]
        if sha256(derived) != item["derived_sha256"]:
            raise RuntimeError(f"derived input hash mismatch: {derived}")
    if sha256(MODEL) != MODEL_SHA:
        raise RuntimeError("model SHA-256 mismatch")
    if sha256(HEADER) != HEADER_SHA:
        raise RuntimeError("SDK header SHA-256 mismatch")

    run_dir = args.run_dir or (
        PROBE_ROOT
        / f"run-handshake-delay-{dt.datetime.now().strftime('%Y%m%dT%H%M%S')}"
    )
    run_dir.mkdir(parents=True, exist_ok=False)
    receipt: dict[str, Any] = {
        "schema": "npu-sync-overlap-handshake-delay-probe/v1",
        "status": "running",
        "scope": {
            "work_only": True,
            "production_modified": False,
            "queue_modified": False,
            "async_api_used": False,
            "single_outstanding_forward": True,
        },
        "expected": {
            "model_sha256": MODEL_SHA,
            "header_sha256": HEADER_SHA,
            "runtime_sha256": RUNTIME_SHA,
            "case_count": 8,
            "iterations_per_case": 20,
            "cycles": "A,B,B,A",
            "startup_handshake": "worker_ready_before_forward",
            "handoff_block_ms": 1.0,
        },
        "inputs": input_manifest,
        "commands": {},
        "remote": {},
    }
    write_json(run_dir / "receipt.json", receipt)

    source = PROBE_ROOT / "src/sync_overlap_probe_handshake_delay.cpp"
    armor_decode = REPO / "simulation/research/npu_armor_decode.cpp"
    host_build = PROBE_ROOT / "build-handshake-delay-host"
    cross_build = PROBE_ROOT / "build-handshake-delay-cross"
    host_build.mkdir(parents=True, exist_ok=True)
    cross_build.mkdir(parents=True, exist_ok=True)
    host_mock_lib = host_build / "libmockcviruntime_probe.so"
    host_probe = host_build / "sync_overlap_probe_handshake_delay"
    cross_probe = cross_build / "sync_overlap_probe_handshake_delay"

    host_mock_build = wsl(
        [
            "/usr/bin/g++",
            "-std=c++17",
            "-O2",
            "-Wall",
            "-Wextra",
            "-fPIC",
            "-shared",
            "-pthread",
            "-I",
            wsl_path(HEADER.parent),
            wsl_path(MOCK_SOURCE),
            "-o",
            wsl_path(host_mock_lib),
        ],
        REPO,
    )
    save_command(run_dir, "host-mock-compile", host_mock_build)
    receipt["commands"]["host_mock_compile"] = {
        key: host_mock_build[key]
        for key in ("argv", "exit_status", "elapsed_s")
    }
    if host_mock_build["exit_status"] != 0:
        raise RuntimeError("host mock compilation failed")

    host_probe_build = wsl(
        [
            "/usr/bin/g++",
            "-std=c++17",
            "-O2",
            "-Wall",
            "-Wextra",
            "-pthread",
            "-I",
            wsl_path(HEADER.parent),
            "-I",
            wsl_path(REPO / "simulation/research"),
            wsl_path(source),
            wsl_path(armor_decode),
            "-ldl",
            "-o",
            wsl_path(host_probe),
        ],
        REPO,
    )
    save_command(run_dir, "host-probe-compile", host_probe_build)
    receipt["commands"]["host_probe_compile"] = {
        key: host_probe_build[key]
        for key in ("argv", "exit_status", "elapsed_s")
    }
    if host_probe_build["exit_status"] != 0:
        raise RuntimeError("host probe compilation failed")

    host_cases = run_dir / "host-cases.txt"
    cases_text = "".join(
        f"{item['case_id']}\t{wsl_path(REPO / item['derived'])}\n"
        for item in input_manifest["cases"]
    )
    host_cases.write_bytes(cases_text.encode("utf-8"))
    host_output = run_dir / "host-smoke-output"
    host_run = wsl(
        [
            wsl_path(host_probe),
            "--model",
            wsl_path(MODEL),
            "--library",
            wsl_path(host_mock_lib),
            "--cases",
            wsl_path(host_cases),
            "--iterations",
            "1",
            "--out-dir",
            wsl_path(host_output),
        ],
        REPO,
        timeout=120,
    )
    save_command(run_dir, "host-smoke", host_run)
    receipt["commands"]["host_smoke"] = {
        key: host_run[key] for key in ("argv", "exit_status", "elapsed_s")
    }
    receipt["host_smoke"] = {}
    if host_run["exit_status"] != 0:
        raise RuntimeError(f"host smoke failed: {host_run['stderr']}")
    with (host_output / "frames.csv").open(
        newline="", encoding="utf-8"
    ) as stream:
        host_frames = list(csv.DictReader(stream))
    with (host_output / "cycles.csv").open(
        newline="", encoding="utf-8"
    ) as stream:
        host_cycles = list(csv.DictReader(stream))
    host_gate_pass = (
        len(host_frames) == 32
        and len(host_cycles) == 4
        and all(int(row["input_mismatch_bytes"]) == 0 for row in host_frames)
        and all(int(row["output_mismatch_bytes"]) == 0 for row in host_frames)
        and all(int(row["output_nonfinite"]) == 0 for row in host_frames)
        and all(int(row["forward_rc"]) == 0 for row in host_frames)
        and all(int(row["worker_exception"]) == 0 for row in host_frames)
        and sum(int(row["final_drain"]) for row in host_frames) == 4
        and sum(
            float(row["next_copy_wall_ms"]) > 0.0
            for row in host_frames
            if row["mode"] == "serial"
        )
        == 0
        and sum(
            float(row["next_copy_wall_ms"]) > 0.0
            for row in host_frames
            if row["mode"] == "overlap"
        )
        == 14
        and sum(
            float(row["thread_start_wall_ms"]) > 0.0
            for row in host_frames
            if row["mode"] == "overlap"
        )
        == 16
        and sum(
            int(row["worker_signal_mono_ns"]) > 0
            and int(row["worker_forward_start_mono_ns"])
            >= int(row["worker_signal_mono_ns"])
            for row in host_frames
            if row["mode"] == "overlap"
        )
        == 16
        and sum(
            int(row["actual_overlap_ns"]) > 0
            for row in host_frames
            if row["mode"] == "overlap"
        )
        > 0
        and sum(
            float(row["handoff_delay_wall_ms"]) >= 1.0
            for row in host_frames
            if row["mode"] == "overlap"
        )
        == 16
        and all(row["strict_pass"] == "1" for row in host_cycles)
    )
    receipt["host_smoke"]["gate_pass"] = host_gate_pass
    if not host_gate_pass:
        raise RuntimeError("host smoke bit-exact gate failed")

    host_exception_output = run_dir / "host-smoke-exception"
    host_exception = wsl(
        [
            wsl_path(host_probe),
            "--model",
            wsl_path(MODEL),
            "--library",
            wsl_path(host_mock_lib),
            "--cases",
            wsl_path(host_cases),
            "--iterations",
            "1",
            "--out-dir",
            wsl_path(host_exception_output),
            "--inject-worker-exception",
        ],
        REPO,
        timeout=120,
    )
    save_command(run_dir, "host-exception", host_exception)
    receipt["host_exception_check"] = {
        "argv": host_exception["argv"],
        "exit_status": host_exception["exit_status"],
        "elapsed_s": host_exception["elapsed_s"],
        "expected_nonzero": True,
    }
    if host_exception["exit_status"] == 0:
        raise RuntimeError("worker exception was not propagated")
    if "injected worker exception" not in host_exception["stderr"]:
        raise RuntimeError("worker exception message was not propagated")

    cross_compile = wsl(
        [
            CROSS,
            "-std=c++17",
            "-O3",
            "-mcpu=c906fdv",
            "-DNPU_ARMOR_DECODE_C906_RVV07",
            "-Wall",
            "-Wextra",
            "-pthread",
            "-I",
            wsl_path(HEADER.parent),
            "-I",
            wsl_path(REPO / "simulation/research"),
            wsl_path(source),
            wsl_path(armor_decode),
            "-ldl",
            "-Wl,-rpath,/usr/bin/lib",
            "-o",
            wsl_path(cross_probe),
        ],
        REPO,
        timeout=180,
    )
    save_command(run_dir, "cross-compile", cross_compile)
    receipt["commands"]["cross_compile"] = {
        key: cross_compile[key]
        for key in ("argv", "exit_status", "elapsed_s")
    }
    if cross_compile["exit_status"] != 0:
        raise RuntimeError("cross compilation failed")

    file_check = wsl(["/usr/bin/file", wsl_path(cross_probe)], REPO)
    save_command(run_dir, "cross-file", file_check)
    if file_check["exit_status"] != 0:
        raise RuntimeError("cross binary inspection failed")
    receipt["artifacts"] = {
        "probe_source": record(source),
        "mock_source": record(MOCK_SOURCE),
        "armor_decode_source": record(armor_decode),
        "host_mock": record(host_mock_lib),
        "host_probe": record(host_probe),
        "cross_probe": record(cross_probe),
        "cross_file": file_check["stdout"].strip(),
    }
    write_json(run_dir / "receipt.json", receipt)

    remote_root = f"/root/npu-sync-overlap-handshake-delay-probe-{run_dir.name}"
    remote_inputs = posixpath.join(remote_root, "inputs")
    remote_out = posixpath.join(remote_root, "out")
    remote_binary = posixpath.join(
        remote_root, "sync_overlap_probe_handshake_delay"
    )
    remote_model = posixpath.join(remote_root, "model.cvimodel")
    remote_cases = posixpath.join(remote_root, "cases.txt")

    client: paramiko.SSHClient | None = None
    execution_complete = False
    try:
        client = connect()
        receipt["remote"]["root"] = remote_root
        for name, command, timeout in (
            ("identity", "uname -a", 15),
            ("boot_id", "cat /proc/sys/kernel/random/boot_id", 15),
            ("cpu_online", "cat /sys/devices/system/cpu/online", 15),
            ("runtime_sha", "sha256sum /usr/bin/lib/libcviruntime.so", 15),
            ("ps_pre", "ps", 15),
            ("temperature_pre", "cat /sys/class/thermal/thermal_zone0/temp", 15),
            (
                "create_remote",
                f"mkdir -p {shlex.quote(remote_inputs)} "
                f"{shlex.quote(remote_out)}",
                15,
            ),
        ):
            result = remote(client, command, timeout)
            receipt["remote"][name] = result
            require_command(result)
        if RUNTIME_SHA not in receipt["remote"]["runtime_sha"]["stdout"]:
            raise RuntimeError("board runtime SHA-256 mismatch")
        if any(
            "sync_overlap_probe_handshake_delay" in line
            for line in receipt["remote"]["ps_pre"]["stdout"].splitlines()
        ):
            raise RuntimeError("prior overlap probe process is still running")

        with client.open_sftp() as sftp:
            sftp.put(str(cross_probe), remote_binary)
            sftp.put(str(MODEL), remote_model)
            for item in input_manifest["cases"]:
                local = REPO / item["derived"]
                sftp.put(
                    str(local),
                    posixpath.join(remote_inputs, local.name),
                )
            remote_cases_text = "".join(
                f"{item['case_id']}\t"
                f"{posixpath.join(remote_inputs, Path(item['derived']).name)}\n"
                for item in input_manifest["cases"]
            )
            with sftp.file(remote_cases, "w") as stream:
                stream.write(remote_cases_text)

        chmod_result = remote(
            client, f"chmod 0700 {shlex.quote(remote_binary)}", 15
        )
        receipt["remote"]["binary_chmod"] = chmod_result
        require_command(chmod_result)
        with client.open_sftp() as sftp:
            binary_stat = sftp.stat(remote_binary)
        binary_mode = stat_module.S_IMODE(binary_stat.st_mode)
        receipt["remote"]["binary_mode"] = {
            "mode_octal": f"{binary_mode:04o}",
            "size": binary_stat.st_size,
            "sftp": True,
        }
        if binary_mode != 0o700:
            raise RuntimeError("uploaded probe mode is not 0700")

        sha_command = (
            f"sha256sum {shlex.quote(remote_binary)} "
            f"{shlex.quote(remote_model)} "
            + " ".join(
                shlex.quote(
                    posixpath.join(remote_inputs, Path(item["derived"]).name)
                )
                for item in input_manifest["cases"]
            )
        )
        sha_result = remote(client, sha_command, 30)
        receipt["remote"]["uploaded_sha256"] = sha_result
        require_command(sha_result)
        uploaded = {
            line.split(None, 1)[1]: line.split(None, 1)[0]
            for line in sha_result["stdout"].splitlines()
            if line.strip()
        }
        if uploaded.get(remote_binary) != sha256(cross_probe):
            raise RuntimeError("uploaded binary SHA mismatch")
        if uploaded.get(remote_model) != MODEL_SHA:
            raise RuntimeError("uploaded model SHA mismatch")
        for item in input_manifest["cases"]:
            remote_input = posixpath.join(
                remote_inputs, Path(item["derived"]).name
            )
            if uploaded.get(remote_input) != item["derived_sha256"]:
                raise RuntimeError(f"uploaded input SHA mismatch: {remote_input}")

        command = (
            f"cd {shlex.quote(remote_root)} && "
            "LD_LIBRARY_PATH=/usr/lib:/usr/bin/lib "
            "./sync_overlap_probe_handshake_delay --model model.cvimodel "
            "--library /usr/bin/lib/libcviruntime.so --cases cases.txt "
            "--iterations 20 --out-dir out"
        )
        probe_run = remote(client, command, timeout=180)
        receipt["remote"]["probe_run"] = probe_run
        (run_dir / "probe.stdout.txt").write_text(
            probe_run["stdout"], encoding="utf-8"
        )
        (run_dir / "probe.stderr.txt").write_text(
            probe_run["stderr"], encoding="utf-8"
        )
        (run_dir / "probe.exit.txt").write_text(
            f"{probe_run['exit_status']}\n", encoding="utf-8"
        )

        download_dir = run_dir / "downloaded"
        download_dir.mkdir()
        relative_files = [
            "probe-meta.txt",
            "frames.csv",
            "cycles.csv",
            *[
                f"goldens/{item['case_id']}.input.bf16"
                for item in input_manifest["cases"]
            ],
            *[
                f"goldens/{item['case_id']}.output.f32"
                for item in input_manifest["cases"]
            ],
        ]
        missing_files: list[str] = []
        with client.open_sftp() as sftp:
            for relative in relative_files:
                remote_path = posixpath.join(remote_out, relative)
                local_path = download_dir / relative
                local_path.parent.mkdir(parents=True, exist_ok=True)
                try:
                    sftp.get(remote_path, str(local_path))
                except FileNotFoundError:
                    missing_files.append(relative)
        if missing_files:
            (download_dir / "missing-files.txt").write_text(
                "".join(value + "\n" for value in missing_files),
                encoding="utf-8",
            )

        for name, command_text in (
            ("ps_post", "ps"),
            ("temperature_post", "cat /sys/class/thermal/thermal_zone0/temp"),
        ):
            result = remote(client, command_text, 15)
            receipt["remote"][name] = result
            require_command(result)

        if probe_run["exit_status"] != 0:
            raise RuntimeError(
                f"probe failed with exit {probe_run['exit_status']}: "
                f"{probe_run['stderr']}"
            )
        if missing_files:
            raise RuntimeError(f"missing downloaded artifacts: {missing_files}")

        summary = summarize(run_dir)
        receipt["results"] = summary
        receipt["status"] = "complete"
        if not summary["gate_pass"]:
            raise RuntimeError(
                "bit-exact input/output gate failed; remote files retained"
            )
        execution_complete = True
    except Exception as error:
        receipt["status"] = "failed"
        receipt["error"] = f"{type(error).__name__}: {error}"
        write_json(run_dir / "receipt.json", receipt)
        raise
    finally:
        if client is not None:
            if execution_complete:
                cleanup = remote(
                    client, f"rm -rf {shlex.quote(remote_root)}", 30
                )
                receipt["remote"]["cleanup"] = cleanup
            else:
                receipt["remote"]["retained_on_failure"] = remote_root
            write_json(run_dir / "receipt.json", receipt)
            client.close()

    print(run_dir)


if __name__ == "__main__":
    main()
