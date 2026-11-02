"""Run the two-model board numeric gate and, only on PASS, the ABBAAB microbench."""

from __future__ import annotations

import base64
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import re
import statistics
import time
from typing import Any

import paramiko


REPO = Path(r"D:\Robomaster code\drone")
SESSION = REPO / r"work\npu-aim-fps-20261103\two-model-preprocess\20261103T030030"
RUN_ROOT = SESSION / f"board-run-{dt.datetime.now().strftime('%Y%m%dT%H%M%S')}"
KNOWN_HOSTS = REPO / r"downloads\nano-ram-recovery\known_hosts"
HOST = "10.132.85.1"
EXPECTED_KNOWN_HOSTS = "7635cc51f0a6c2ac51a13b875d47369179587d008ea7c931b5f5847dd8b18ea1"
EXPECTED_FINGERPRINT = "SHA256:SlxnDOeQoFunLSOMW9tch6nRiAfVplHvDZpmRXuMOfQ"
EXPECTED_RUNTIME = "805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f"

PROTOTYPE = SESSION / "board-target/two_model_preprocess"
PREFIX_MODEL = SESSION / "build-quant-output/prep_only_dwconv_bf16_direct.cvimodel"
C_MODEL = (
    REPO
    / r"work\npu-aim-fps-20261102\stream-capture\prepared-sessions"
      r"\20261102T070419-7192cf08-candidate\model.cvimodel"
)
FIXTURE_ROOT = REPO / r"work\npu-aim-fps-20261101\fixture"
OFFLINE_REPORT = SESSION / "receipts/prefix-quant-output-c-offline-8case.json"

FIXTURE_NAMES = [
    "frame_000006.ppm",
    "frame_000300.ppm",
    "frame_000700.ppm",
    "frame_000842.ppm",
    "frame_001100.ppm",
    "frame_001400.ppm",
    "frame_001600.ppm",
]
CASE_NAMES = [name.removesuffix(".ppm") for name in FIXTURE_NAMES] + ["sweep_all256_rgb"]
RAW_TYPES = {
    "production-bf16": (".u16.bin", 3 * 480 * 640 * 2),
    "production-bf16-expanded": (".u32.bin", 3 * 480 * 640 * 4),
    "prefix-u8": (".u8.bin", 3 * 480 * 640),
    "prefix-bf16": (".u16.bin", 3 * 480 * 640 * 2),
    "handoff-bf16": (".u16.bin", 3 * 480 * 640 * 2),
    "c-a": (".f32.bin", 21 * 6300 * 4),
    "c-b": (".f32.bin", 21 * 6300 * 4),
}


def now_local() -> str:
    return dt.datetime.now().astimezone().isoformat(timespec="milliseconds")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
        newline="\n",
    )


def run_remote(
    client: paramiko.SSHClient,
    label: str,
    command: str,
    timeout: int,
) -> dict[str, Any]:
    directory = RUN_ROOT / "remote-commands"
    directory.mkdir(parents=True, exist_ok=True)
    stdout_path = directory / f"{label}.stdout.txt"
    stderr_path = directory / f"{label}.stderr.txt"
    exit_path = directory / f"{label}.exit"
    started = time.monotonic()
    try:
        _, stdout, stderr = client.exec_command(command, timeout=timeout)
        out = stdout.read().decode("utf-8", errors="replace")
        err = stderr.read().decode("utf-8", errors="replace")
        status = stdout.channel.recv_exit_status()
    except Exception as error:
        out = ""
        err = f"{type(error).__name__}: {error}\n"
        status = None
    stdout_path.write_text(out, encoding="utf-8", newline="\n")
    stderr_path.write_text(err, encoding="utf-8", newline="\n")
    exit_path.write_text(
        "null\n" if status is None else f"{status}\n",
        encoding="utf-8",
        newline="\n",
    )
    return {
        "command": command,
        "exit_status": status,
        "timed_out": status is None,
        "elapsed_seconds": round(time.monotonic() - started, 3),
        "stdout": out,
        "stderr": err,
        "stdout_path": str(stdout_path),
        "stdout_bytes": stdout_path.stat().st_size,
        "stdout_sha256": sha256(stdout_path),
        "stderr_path": str(stderr_path),
        "stderr_bytes": stderr_path.stat().st_size,
        "stderr_sha256": sha256(stderr_path),
    }


def ensure_remote_dir(sftp: paramiko.SFTPClient, path: str) -> None:
    parts = [part for part in path.split("/") if part]
    current = ""
    for part in parts:
        current += "/" + part
        try:
            sftp.stat(current)
        except IOError:
            sftp.mkdir(current, mode=0o700)


def upload_file(
    sftp: paramiko.SFTPClient,
    local: Path,
    remote: str,
) -> dict[str, Any]:
    sftp.put(str(local), remote)
    return {
        "local": str(local),
        "remote": remote,
        "bytes": local.stat().st_size,
        "sha256": sha256(local),
    }


def download_file(
    sftp: paramiko.SFTPClient,
    remote: str,
    local: Path,
    expected_bytes: int | None = None,
) -> dict[str, Any]:
    local.parent.mkdir(parents=True, exist_ok=True)
    sftp.get(remote, str(local))
    size = local.stat().st_size
    if expected_bytes is not None and size != expected_bytes:
        raise RuntimeError(f"{remote}: size {size} != expected {expected_bytes}")
    return {
        "remote": remote,
        "local": str(local),
        "bytes": size,
        "sha256": sha256(local),
    }


def remote_sha_records(text: str) -> dict[str, str]:
    records: dict[str, str] = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 2 and re.fullmatch(r"[0-9a-fA-F]{64}", parts[0]):
            records[parts[-1]] = parts[0].lower()
    return records


def summarize_run_means(metrics: list[dict[str, Any]], case: str) -> dict[str, Any]:
    runs = [item["metrics"] for item in metrics if item["case"] == case]
    totals = [float(run["total"]["mean_ms"]) for run in runs]
    return {
        "runs": len(runs),
        "total_mean_ms": totals,
        "mean_of_run_means_ms": statistics.fmean(totals),
        "min_run_mean_ms": min(totals),
        "max_run_mean_ms": max(totals),
        "write_mean_ms": statistics.fmean(float(run["write"]["mean_ms"]) for run in runs),
        "prefix_forward_mean_ms": (
            statistics.fmean(float(run["prefix_forward"]["mean_ms"]) for run in runs)
            if case == "b"
            else 0.0
        ),
        "handoff_mean_ms": (
            statistics.fmean(float(run["handoff"]["mean_ms"]) for run in runs)
            if case == "b"
            else 0.0
        ),
        "c_forward_mean_ms": statistics.fmean(float(run["c_forward"]["mean_ms"]) for run in runs),
    }


def main() -> int:
    RUN_ROOT.mkdir(parents=True, exist_ok=False)
    result: dict[str, Any] = {
        "schema": "two-model-board-gate-bench/v1",
        "started_local": now_local(),
        "host": HOST,
        "local_run_root": str(RUN_ROOT),
        "known_hosts_path": str(KNOWN_HOSTS),
        "known_hosts_sha256": sha256(KNOWN_HOSTS),
        "trusted_local_key_fingerprint": EXPECTED_FINGERPRINT,
        "trusted_local_key_fingerprint_matches": (
            sha256(KNOWN_HOSTS) == EXPECTED_KNOWN_HOSTS
        ),
        "remote_host_key_received": False,
        "remote_identity_verified": False,
        "ssh_connection_count": 0,
        "gate_status": "not_started",
        "benchmark_status": "not_started",
        "status": "starting",
    }
    if not result["trusted_local_key_fingerprint_matches"]:
        result["status"] = "failed_local_known_hosts"
        write_json(RUN_ROOT / "board-run.json", result)
        return 2

    for path in [PROTOTYPE, PREFIX_MODEL, C_MODEL, OFFLINE_REPORT]:
        if not path.is_file():
            raise RuntimeError(f"missing local artifact: {path}")
    if sha256(PREFIX_MODEL) != "1f501e8ecc03b1b4f88d6f1372438ed69235b8c8aa17227b09355aac0d630e8c":
        raise RuntimeError("prefix model SHA-256 mismatch")
    if sha256(C_MODEL) != "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a":
        raise RuntimeError("C model SHA-256 mismatch")

    remote_root = (
        "/root/two-model-preprocess-"
        + dt.datetime.now().strftime("%Y%m%dT%H%M%S%f")
    )
    result["remote_root"] = remote_root
    client = paramiko.SSHClient()
    client.load_host_keys(str(KNOWN_HOSTS))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    original_connect = paramiko.SSHClient.connect
    connect_calls = 0

    def counted_connect(self: paramiko.SSHClient, *args: Any, **kwargs: Any) -> Any:
        nonlocal connect_calls
        connect_calls += 1
        return original_connect(self, *args, **kwargs)

    paramiko.SSHClient.connect = counted_connect  # type: ignore[assignment]
    try:
        client.connect(
            HOST,
            username="root",
            password=os.environ.get("NANO_SSH_PASSWORD", "root"),
            timeout=20,
            banner_timeout=20,
            auth_timeout=20,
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
    except Exception as error:
        result["ssh_connection_count"] = connect_calls
        result["status"] = "ssh_unreachable"
        result["ssh_error"] = f"{type(error).__name__}: {error}"
        result["finished_local"] = now_local()
        write_json(RUN_ROOT / "board-run.json", result)
        return 3
    finally:
        paramiko.SSHClient.connect = original_connect  # type: ignore[assignment]

    sftp: paramiko.SFTPClient | None = None
    try:
        transport = client.get_transport()
        if transport is None:
            raise RuntimeError("SSH transport unavailable")
        host_key = transport.get_remote_server_key()
        fingerprint = (
            "SHA256:"
            + base64.b64encode(hashlib.sha256(host_key.asbytes()).digest())
            .decode("ascii")
            .rstrip("=")
        )
        result["ssh_connection_count"] = connect_calls
        result["remote_host_key_received"] = True
        result["remote_host_key"] = {
            "type": host_key.get_name(),
            "fingerprint": fingerprint,
        }
        result["remote_identity_verified"] = bool(
            connect_calls == 1
            and host_key.get_name() == "ssh-ed25519"
            and fingerprint == EXPECTED_FINGERPRINT
        )
        if not result["remote_identity_verified"]:
            result["status"] = "remote_host_key_mismatch"
            return 4
        transport.set_keepalive(15)
        sftp = client.open_sftp()

        result["pre_commands"] = {
            "boot_id": run_remote(client, "pre-boot-id", "cat /proc/sys/kernel/random/boot_id", 30),
            "uptime": run_remote(client, "pre-uptime", "cat /proc/uptime", 30),
            "runtime": run_remote(
                client,
                "pre-runtime",
                "sha256sum /usr/bin/lib/libcviruntime.so",
                30,
            ),
            "thermal": run_remote(
                client,
                "pre-thermal",
                "cat /sys/class/thermal/thermal_zone0/temp",
                30,
            ),
            "ps": run_remote(client, "pre-ps", "ps", 30),
            "remote_absent": run_remote(client, "remote-absent", f"test ! -e {remote_root}", 30),
        }
        if result["pre_commands"]["remote_absent"]["exit_status"] != 0:
            result["status"] = "remote_directory_exists"
            return 5
        runtime_line = result["pre_commands"]["runtime"]["stdout"].split()
        actual_runtime = runtime_line[0].lower() if runtime_line else None
        result["runtime_sha256"] = actual_runtime
        if actual_runtime != EXPECTED_RUNTIME:
            result["status"] = "runtime_mismatch"
            return 6

        ensure_remote_dir(sftp, remote_root)
        ensure_remote_dir(sftp, remote_root + "/fixtures")
        ensure_remote_dir(sftp, remote_root + "/gate-raw")
        ensure_remote_dir(sftp, remote_root + "/bench")
        sftp.chmod(remote_root, 0o700)

        upload_specs = [
            (PROTOTYPE, remote_root + "/two_model_preprocess"),
            (PREFIX_MODEL, remote_root + "/prefix_bf16_direct.cvimodel"),
            (C_MODEL, remote_root + "/cstrategy1.cvimodel"),
        ]
        upload_specs.extend(
            (FIXTURE_ROOT / name, remote_root + "/fixtures/" + name)
            for name in FIXTURE_NAMES
        )
        result["uploads"] = [upload_file(sftp, local, remote) for local, remote in upload_specs]
        sftp.chmod(remote_root + "/two_model_preprocess", 0o700)

        remote_paths = " ".join(item["remote"] for item in result["uploads"])
        verify = run_remote(
            client,
            "uploaded-sha256",
            f"sha256sum {remote_paths}",
            120,
        )
        if verify["exit_status"] != 0:
            result["status"] = "upload_hash_command_failed"
            return 7
        remote_hashes = remote_sha_records(verify["stdout"])
        upload_mismatches = []
        for item in result["uploads"]:
            if remote_hashes.get(item["remote"]) != item["sha256"]:
                upload_mismatches.append(item["remote"])
        result["upload_sha_mismatches"] = upload_mismatches
        if upload_mismatches:
            result["status"] = "upload_hash_mismatch"
            return 8

        common = (
            "env LD_LIBRARY_PATH=/usr/lib:/usr/bin/lib "
            f"{remote_root}/two_model_preprocess "
            f"--library /usr/bin/lib/libcviruntime.so "
            f"--prefix-model {remote_root}/prefix_bf16_direct.cvimodel "
            f"--c-model {remote_root}/cstrategy1.cvimodel "
            f"--fixture-root {remote_root}/fixtures"
        )
        gate_command = (
            common
            + f" --mode gate --output {remote_root}/gate-raw"
        )
        result["gate_command"] = run_remote(client, "numeric-gate", gate_command, 300)
        gate_base_local = RUN_ROOT / "downloads/gate-report-base.json"
        gate_base_remote = remote_root + "/gate-raw/gate-report-base.json"
        gate_base_record = download_file(sftp, gate_base_remote, gate_base_local)
        gate_base = json.loads(gate_base_local.read_text(encoding="utf-8"))
        raw_records: dict[str, dict[str, dict[str, Any]]] = {}
        for raw_type, (suffix, expected_size) in RAW_TYPES.items():
            raw_records[raw_type] = {}
            for case in CASE_NAMES:
                remote = f"{remote_root}/gate-raw/{raw_type}/{case}{suffix}"
                local = RUN_ROOT / f"downloads/gate-raw/{raw_type}/{case}{suffix}"
                raw_records[raw_type][case] = download_file(
                    sftp, remote, local, expected_bytes=expected_size
                )

        offline = json.loads(OFFLINE_REPORT.read_text(encoding="utf-8"))
        offline_by_case = {case["frame"]: case for case in offline["cases"]}
        gate_checks = []
        for case in CASE_NAMES:
            production_hash = raw_records["production-bf16"][case]["sha256"]
            expanded_hash = raw_records["production-bf16-expanded"][case]["sha256"]
            prefix_hash = raw_records["prefix-bf16"][case]["sha256"]
            handoff_hash = raw_records["handoff-bf16"][case]["sha256"]
            c_a_hash = raw_records["c-a"][case]["sha256"]
            c_b_hash = raw_records["c-b"][case]["sha256"]
            expected_offline = offline_by_case[case]["prefix"]["expected_bf16_sha256"]
            gate_checks.append(
                {
                    "case": case,
                    "production_bf16_sha256": production_hash,
                    "production_expanded_uint32_sha256": expanded_hash,
                    "production_vs_prefix": production_hash == prefix_hash,
                    "production_vs_handoff": production_hash == handoff_hash,
                    "c_a_vs_c_b": c_a_hash == c_b_hash,
                    "production_vs_offline_expected": production_hash == expected_offline,
                    "production_u16_bytes": raw_records["production-bf16"][case]["bytes"],
                    "production_expanded_u32_bytes": raw_records["production-bf16-expanded"][case]["bytes"],
                }
            )
        gate_raw_consistent = all(
            item["production_vs_prefix"]
            and item["production_vs_handoff"]
            and item["c_a_vs_c_b"]
            and item["production_vs_offline_expected"]
            for item in gate_checks
        )
        gate_summary = gate_base.get("summary", {})
        gate_pass = bool(
            result["gate_command"]["exit_status"] == 0
            and gate_summary.get("status") == "PASS"
            and gate_raw_consistent
        )
        result["gate_status"] = "PASS" if gate_pass else "FAIL"
        result["numeric_gate"] = {
            "base_report": gate_base_record,
            "summary": gate_summary,
            "raw_checks": gate_checks,
            "raw_file_records": raw_records,
            "host_recheck_pass": gate_raw_consistent,
        }
        write_json(RUN_ROOT / "numeric-gate-final.json", result["numeric_gate"])
        if not gate_pass:
            result["status"] = "numeric_gate_failed"
            return 9

        schedule = ["a", "b", "b", "a", "a", "b"]
        benchmark_runs = []
        for index, case_name in enumerate(schedule, start=1):
            remote_result = f"{remote_root}/bench/run-{index:02d}-{case_name}.json"
            command = (
                common
                + f" --mode bench --case {case_name} --warmup 10 --iterations 100 "
                + f"--output {remote_result}"
            )
            command_record = run_remote(
                client,
                f"bench-{index:02d}-{case_name}",
                command,
                300,
            )
            local_result = RUN_ROOT / f"downloads/bench/run-{index:02d}-{case_name}.json"
            download_record = download_file(sftp, remote_result, local_result)
            metrics = json.loads(local_result.read_text(encoding="utf-8"))
            benchmark_runs.append(
                {
                    "schedule_index": index,
                    "case": case_name,
                    "exit_status": command_record["exit_status"],
                    "command": command_record,
                    "result": download_record,
                    "metrics": metrics,
                }
            )
        bench_exits_ok = all(run["exit_status"] == 0 for run in benchmark_runs)
        aggregate_hashes = {
            run["metrics"]["aggregate_output_fnv1a64"] for run in benchmark_runs
        }
        if not bench_exits_ok or len(aggregate_hashes) != 1:
            result["benchmark_status"] = "FAIL"
            result["benchmark_runs"] = benchmark_runs
            result["benchmark_failure"] = {
                "all_exits_zero": bench_exits_ok,
                "aggregate_hashes": sorted(aggregate_hashes),
            }
            result["status"] = "benchmark_output_mismatch"
            return 10

        a_summary = summarize_run_means(benchmark_runs, "a")
        b_summary = summarize_run_means(benchmark_runs, "b")
        stable_benefit = b_summary["max_run_mean_ms"] < a_summary["min_run_mean_ms"]
        benchmark_summary = {
            "schema": "two-model-benchmark-summary/v1",
            "schedule": schedule,
            "warmup_per_run": 10,
            "iterations_per_run": 100,
            "runs": benchmark_runs,
            "case_a": a_summary,
            "case_b": b_summary,
            "b_minus_a_total_mean_ms": (
                b_summary["mean_of_run_means_ms"] - a_summary["mean_of_run_means_ms"]
            ),
            "stable_benefit_strong_gate": stable_benefit,
            "aggregate_output_fnv1a64": next(iter(aggregate_hashes)),
            "recommend_full_pipeline": stable_benefit,
        }
        write_json(RUN_ROOT / "microbench-summary.json", benchmark_summary)
        result["benchmark_status"] = "PASS"
        result["benchmark_summary"] = {
            "case_a": a_summary,
            "case_b": b_summary,
            "b_minus_a_total_mean_ms": benchmark_summary["b_minus_a_total_mean_ms"],
            "stable_benefit_strong_gate": stable_benefit,
            "recommend_full_pipeline": stable_benefit,
            "aggregate_output_fnv1a64": benchmark_summary["aggregate_output_fnv1a64"],
        }

        result["post_commands"] = {
            "thermal": run_remote(
                client,
                "post-thermal",
                "cat /sys/class/thermal/thermal_zone0/temp",
                30,
            ),
            "ps": run_remote(client, "post-ps", "ps", 30),
        }
        process_text = result["post_commands"]["ps"]["stdout"]
        leftover = [
            line
            for line in process_text.splitlines()
            if re.search(r"two_model_preprocess|npu_forward_runner|stream_capture", line)
        ]
        result["postflight_leftover_process_lines"] = leftover
        if leftover:
            result["status"] = "postflight_process_left"
            return 11
        result["status"] = "completed"
        return 0
    except Exception as error:
        result["status"] = "exception"
        result["exception"] = f"{type(error).__name__}: {error}"
        return 12
    finally:
        result["finished_local"] = now_local()
        if sftp is not None:
            sftp.close()
        client.close()
        write_json(RUN_ROOT / "board-run.json", result)


if __name__ == "__main__":
    raise SystemExit(main())
