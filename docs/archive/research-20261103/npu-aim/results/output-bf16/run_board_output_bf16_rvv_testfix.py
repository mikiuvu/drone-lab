"""Run the output-BF16 board numeric gate and, only on PASS, the ABBAAB microbench."""

from __future__ import annotations

import base64
import datetime as dt
import hashlib
import json
import math
import os
from pathlib import Path
import re
import statistics
import struct
import time
from typing import Any

import paramiko


REPO = Path(r"D:\Robomaster code\drone")
STAGE = REPO / r"work\npu-aim-fps-20261103/output-bf16"
RUN_ROOT = STAGE / f"board-run-rvv-testfix-{dt.datetime.now().strftime('%Y%m%dT%H%M%S')}"
KNOWN_HOSTS = REPO / r"downloads\nano-ram-recovery\known_hosts"
HOST = "10.132.85.1"
EXPECTED_KNOWN_HOSTS = "7635cc51f0a6c2ac51a13b875d47369179587d008ea7c931b5f5847dd8b18ea1"
EXPECTED_FINGERPRINT = "SHA256:SlxnDOeQoFunLSOMW9tch6nRiAfVplHvDZpmRXuMOfQ"
EXPECTED_RUNTIME = "805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f"

PROTOTYPE = STAGE / "board-target/output_bf16_board_rvv_testfix"
BASELINE_MODEL = (
    REPO
    / r"work/npu-aim-fps-20261102/stream-capture/prepared-sessions"
      r"/20261102T070419-7192cf08-candidate/model.cvimodel"
)
CANDIDATE_MODEL = (
    STAGE
    / r"build/infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu_strategy1_output_bf16.cvimodel"
)
FIXTURE_ROOT = REPO / r"work/npu-aim-fps-20261101/fixture"

BASELINE_MODEL_SHA = "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a"
CANDIDATE_MODEL_SHA = "5ab0e73d3506d404c9353296d025c1674d221d0f69cce075e955ad34c30d11ef"
FIXTURE_NAMES = [
    "frame_000006.ppm",
    "frame_000300.ppm",
    "frame_000700.ppm",
    "frame_000842.ppm",
    "frame_001100.ppm",
    "frame_001400.ppm",
    "frame_001600.ppm",
]
CASE_NAMES = [name.removesuffix(".ppm") for name in FIXTURE_NAMES] + [
    "sweep_all256_rgb"
]
INPUT_U16_BYTES = 3 * 480 * 640 * 2
OUTPUT_FP32_BYTES = 21 * 6300 * 4
OUTPUT_BF16_BYTES = 21 * 6300 * 2
OUTPUT_COUNT = 21 * 6300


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
    current = ""
    for part in [item for item in path.split("/") if item]:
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


def count_nonfinite_fp32(path: Path) -> int:
    data = path.read_bytes()
    if len(data) % 4 != 0:
        raise RuntimeError(f"{path}: FP32 byte count is not divisible by four")
    return sum(
        not math.isfinite(value)
        for value in struct.unpack(f"<{len(data) // 4}f", data)
    )


def expand_bf16_file(path: Path) -> bytes:
    data = path.read_bytes()
    if len(data) != OUTPUT_BF16_BYTES:
        raise RuntimeError(f"{path}: unexpected BF16 size {len(data)}")
    values = struct.unpack(f"<{OUTPUT_COUNT}H", data)
    return b"".join(struct.pack("<I", value << 16) for value in values)


def run_metric_summary(
    runs: list[dict[str, Any]],
    case_name: str,
) -> dict[str, Any]:
    selected = [run["metrics"] for run in runs if run["case"] == case_name]

    def means(stage: str) -> list[float]:
        return [float(metrics[stage]["mean_ms"]) for metrics in selected]

    totals = means("total")
    return {
        "runs": len(selected),
        "total_mean_ms": totals,
        "mean_of_run_means_ms": statistics.fmean(totals),
        "min_run_mean_ms": min(totals),
        "max_run_mean_ms": max(totals),
        "input_write_mean_ms": statistics.fmean(means("input_write")),
        "forward_mean_ms": statistics.fmean(means("forward")),
        "output_pointer_mean_ms": statistics.fmean(means("output_pointer")),
        "expansion_mean_ms": (
            statistics.fmean(means("expansion")) if case_name == "b" else 0.0
        ),
    }


def main() -> int:
    RUN_ROOT.mkdir(parents=True, exist_ok=False)
    result: dict[str, Any] = {
        "schema": "output-bf16-board-run/v1",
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

    for path in [PROTOTYPE, BASELINE_MODEL, CANDIDATE_MODEL]:
        if not path.is_file():
            raise RuntimeError(f"missing local artifact: {path}")
    for name in FIXTURE_NAMES:
        if not (FIXTURE_ROOT / name).is_file():
            raise RuntimeError(f"missing fixture: {FIXTURE_ROOT / name}")
    if sha256(BASELINE_MODEL) != BASELINE_MODEL_SHA:
        raise RuntimeError("baseline C model SHA-256 mismatch")
    if sha256(CANDIDATE_MODEL) != CANDIDATE_MODEL_SHA:
        raise RuntimeError("candidate BF16-output model SHA-256 mismatch")

    remote_root = "/root/output-bf16-rvv-testfix-" + dt.datetime.now().strftime(
        "%Y%m%dT%H%M%S%f"
    )
    result["remote_root"] = remote_root

    client = paramiko.SSHClient()
    client.load_host_keys(str(KNOWN_HOSTS))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    original_connect = paramiko.SSHClient.connect
    connect_calls = 0

    def counted_connect(
        self: paramiko.SSHClient,
        *args: Any,
        **kwargs: Any,
    ) -> Any:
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
            "boot_id": run_remote(
                client, "pre-boot-id", "cat /proc/sys/kernel/random/boot_id", 30
            ),
            "uptime": run_remote(client, "pre-uptime", "cat /proc/uptime", 30),
            "date": run_remote(client, "pre-date", "date", 30),
            "runtime": run_remote(
                client,
                "pre-runtime",
                "sha256sum /usr/bin/lib/libcviruntime.so",
                30,
            ),
            "temperature": run_remote(
                client,
                "pre-temperature",
                "cat /sys/class/thermal/thermal_zone0/temp",
                30,
            ),
            "loadavg": run_remote(
                client, "pre-loadavg", "cat /proc/loadavg", 30
            ),
            "ps": run_remote(client, "pre-ps", "ps", 30),
            "file_nr": run_remote(
                client, "pre-file-nr", "cat /proc/sys/fs/file-nr", 30
            ),
            "remote_absent": run_remote(
                client, "remote-absent", f"test ! -e {remote_root}", 30
            ),
        }
        pre_exits = {
            name: record["exit_status"]
            for name, record in result["pre_commands"].items()
        }
        result["pre_command_exits"] = pre_exits
        if any(status != 0 for status in pre_exits.values()):
            result["status"] = "preflight_command_failed"
            return 5

        runtime_parts = result["pre_commands"]["runtime"]["stdout"].split()
        actual_runtime = runtime_parts[0].lower() if runtime_parts else None
        result["runtime_sha256"] = actual_runtime
        if actual_runtime != EXPECTED_RUNTIME:
            result["status"] = "runtime_mismatch"
            return 6

        suspicious_re = re.compile(
            r"output_bf16_board|two_model_preprocess|npu_forward_runner|"
            r"stream_capture|run_remote\.sh"
        )
        pre_leftovers = [
            line
            for line in result["pre_commands"]["ps"]["stdout"].splitlines()
            if suspicious_re.search(line)
        ]
        result["pre_leftover_process_lines"] = pre_leftovers
        if pre_leftovers:
            result["status"] = "residual_inference_process"
            return 7

        ensure_remote_dir(sftp, remote_root)
        ensure_remote_dir(sftp, remote_root + "/fixtures")
        ensure_remote_dir(sftp, remote_root + "/gate-raw")
        ensure_remote_dir(sftp, remote_root + "/bench")
        sftp.chmod(remote_root, 0o700)

        upload_specs = [
            (PROTOTYPE, remote_root + "/output_bf16_board_rvv_testfix"),
            (BASELINE_MODEL, remote_root + "/baseline_cstrategy1.cvimodel"),
            (CANDIDATE_MODEL, remote_root + "/candidate_output_bf16.cvimodel"),
        ]
        upload_specs.extend(
            (FIXTURE_ROOT / name, remote_root + "/fixtures/" + name)
            for name in FIXTURE_NAMES
        )
        result["uploads"] = [
            upload_file(sftp, local, remote) for local, remote in upload_specs
        ]
        sftp.chmod(remote_root + "/output_bf16_board_rvv_testfix", 0o700)

        uploaded_paths = " ".join(item["remote"] for item in result["uploads"])
        verify = run_remote(
            client,
            "uploaded-sha256",
            f"sha256sum {uploaded_paths}",
            120,
        )
        result["upload_sha_command"] = verify
        if verify["exit_status"] != 0:
            result["status"] = "upload_hash_command_failed"
            return 8
        remote_hashes = remote_sha_records(verify["stdout"])
        upload_mismatches = [
            item["remote"]
            for item in result["uploads"]
            if remote_hashes.get(item["remote"]) != item["sha256"]
        ]
        result["upload_sha_mismatches"] = upload_mismatches
        if upload_mismatches:
            result["status"] = "upload_hash_mismatch"
            return 9

        common = (
            "env LD_LIBRARY_PATH=/usr/lib:/usr/bin/lib "
            f"{remote_root}/output_bf16_board_rvv_testfix "
            "--library /usr/bin/lib/libcviruntime.so "
            f"--baseline-model {remote_root}/baseline_cstrategy1.cvimodel "
            f"--candidate-model {remote_root}/candidate_output_bf16.cvimodel "
            f"--fixture-root {remote_root}/fixtures"
        )
        conversion_command = (
            f"{remote_root}/output_bf16_board_rvv_testfix "
            f"--mode conversion-test --output {remote_root}/gate-raw"
        )
        conversion = run_remote(
            client, "conversion-test", conversion_command, 300
        )
        conversion_record = download_file(
            sftp,
            remote_root + "/gate-raw/conversion-test.json",
            RUN_ROOT / "downloads/gate-raw/conversion-test.json",
        )
        conversion_report = json.loads(
            (RUN_ROOT / "downloads/gate-raw/conversion-test.json").read_text(
                encoding="utf-8"
            )
        )
        conversion_pass = bool(
            conversion["exit_status"] == 0
            and conversion_report.get("status") == "PASS"
            and conversion_report.get("exhaustive_bf16_patterns") == 65536
            and conversion_report.get("exhaustive_bit_diff") == 0
            and conversion_report.get("tail_bit_diff") == 0
            and conversion_report.get("guard_bit_diff") == 0
            and len(conversion_report.get("tail_cases", [])) >= 13
        )
        result["conversion_test"] = {
            "command": conversion,
            "report": conversion_record,
            "status": "PASS" if conversion_pass else "FAIL",
            "summary": conversion_report,
        }
        write_json(
            RUN_ROOT / "conversion-test-final.json", result["conversion_test"]
        )
        if not conversion_pass:
            result["status"] = "conversion_test_failed"
            return 10

        gate_temperature_before = run_remote(
            client,
            "gate-temperature-before",
            "cat /sys/class/thermal/thermal_zone0/temp",
            30,
        )
        gate_command = common + f" --mode gate --output {remote_root}/gate-raw"
        gate = run_remote(client, "numeric-gate", gate_command, 300)
        result["gate_command"] = gate
        result["gate_temperature_before"] = gate_temperature_before
        result["gate_temperature_after"] = run_remote(
            client,
            "gate-temperature-after",
            "cat /sys/class/thermal/thermal_zone0/temp",
            30,
        )

        report_record = download_file(
            sftp,
            remote_root + "/gate-raw/gate-report.json",
            RUN_ROOT / "downloads/gate-raw/gate-report.json",
        )
        gate_report = json.loads(
            (RUN_ROOT / "downloads/gate-raw/gate-report.json").read_text(
                encoding="utf-8"
            )
        )
        raw_records: dict[str, dict[str, dict[str, Any]]] = {}
        raw_kinds = {
            "inputs-baseline": (".u16.bin", INPUT_U16_BYTES),
            "inputs-candidate": (".u16.bin", INPUT_U16_BYTES),
            "outputs-baseline-fp32": (".f32.bin", OUTPUT_FP32_BYTES),
            "outputs-candidate-bf16": (".u16.bin", OUTPUT_BF16_BYTES),
            "outputs-candidate-expanded-fp32": (".f32.bin", OUTPUT_FP32_BYTES),
        }
        for kind, (suffix, expected_size) in raw_kinds.items():
            raw_records[kind] = {}
            for case in CASE_NAMES:
                raw_records[kind][case] = download_file(
                    sftp,
                    f"{remote_root}/gate-raw/{kind}/{case}{suffix}",
                    RUN_ROOT / f"downloads/gate-raw/{kind}/{case}{suffix}",
                    expected_bytes=expected_size,
                )

        host_checks = []
        for case in CASE_NAMES:
            baseline_input = Path(raw_records["inputs-baseline"][case]["local"])
            candidate_input = Path(raw_records["inputs-candidate"][case]["local"])
            baseline_output = Path(
                raw_records["outputs-baseline-fp32"][case]["local"]
            )
            candidate_bf16 = Path(
                raw_records["outputs-candidate-bf16"][case]["local"]
            )
            candidate_expanded = Path(
                raw_records["outputs-candidate-expanded-fp32"][case]["local"]
            )
            independent_expanded = expand_bf16_file(candidate_bf16)
            host_checks.append(
                {
                    "case": case,
                    "input_u16_equal": baseline_input.read_bytes()
                    == candidate_input.read_bytes(),
                    "baseline_vs_candidate_expanded_equal": baseline_output.read_bytes()
                    == candidate_expanded.read_bytes(),
                    "independent_bf16_expansion_equal": independent_expanded
                    == candidate_expanded.read_bytes(),
                    "baseline_nonfinite": count_nonfinite_fp32(baseline_output),
                    "candidate_nonfinite": count_nonfinite_fp32(candidate_expanded),
                }
            )

        summary = gate_report.get("summary", {})
        gate_pass = bool(
            gate["exit_status"] == 0
            and summary.get("status") == "PASS"
            and summary.get("input_u16_diff") == 0
            and summary.get("output_fp32_bit_diff") == 0
            and summary.get("baseline_nonfinite") == 0
            and summary.get("candidate_nonfinite") == 0
            and summary.get("total_elements") == len(CASE_NAMES) * OUTPUT_COUNT
            and all(
                item["input_u16_equal"]
                and item["baseline_vs_candidate_expanded_equal"]
                and item["independent_bf16_expansion_equal"]
                and item["baseline_nonfinite"] == 0
                and item["candidate_nonfinite"] == 0
                for item in host_checks
            )
        )
        result["gate_status"] = "PASS" if gate_pass else "FAIL"
        result["numeric_gate"] = {
            "report": report_record,
            "remote_summary": summary,
            "host_checks": host_checks,
            "raw_file_records": raw_records,
        }
        write_json(RUN_ROOT / "numeric-gate-final.json", result["numeric_gate"])
        if not gate_pass:
            result["status"] = "numeric_gate_failed"
            return 11

        schedule = ["a", "b", "b", "a", "a", "b"]
        benchmark_runs = []
        for index, case_name in enumerate(schedule, start=1):
            before = run_remote(
                client,
                f"bench-{index:02d}-{case_name}-temperature-before",
                "cat /sys/class/thermal/thermal_zone0/temp",
                30,
            )
            remote_result = (
                f"{remote_root}/bench/run-{index:02d}-{case_name}.json"
            )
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
            after = run_remote(
                client,
                f"bench-{index:02d}-{case_name}-temperature-after",
                "cat /sys/class/thermal/thermal_zone0/temp",
                30,
            )
            local_result = (
                RUN_ROOT / f"downloads/bench/run-{index:02d}-{case_name}.json"
            )
            download = download_file(sftp, remote_result, local_result)
            metrics = json.loads(local_result.read_text(encoding="utf-8"))
            benchmark_runs.append(
                {
                    "schedule_index": index,
                    "case": case_name,
                    "exit_status": command_record["exit_status"],
                    "temperature_before": before,
                    "temperature_after": after,
                    "command": command_record,
                    "result": download,
                    "metrics": metrics,
                }
            )

        bench_exits_ok = all(
            run["exit_status"] == 0 for run in benchmark_runs
        )
        aggregate_hashes = {
            run["metrics"]["rolling_output_fnv1a64"]
            for run in benchmark_runs
        }
        result["benchmark_runs"] = benchmark_runs
        measured_frame_counts = {
            run["metrics"]["measured_frame_count"] for run in benchmark_runs
        }
        if (
            not bench_exits_ok
            or len(aggregate_hashes) != 1
            or measured_frame_counts != {100}
        ):
            result["benchmark_status"] = "FAIL"
            result["benchmark_failure"] = {
                "all_exits_zero": bench_exits_ok,
                "aggregate_hashes": sorted(aggregate_hashes),
                "measured_frame_counts": sorted(measured_frame_counts),
            }
            result["status"] = "benchmark_output_mismatch"
            return 12

        a_summary = run_metric_summary(benchmark_runs, "a")
        b_summary = run_metric_summary(benchmark_runs, "b")
        stable_benefit = (
            b_summary["max_run_mean_ms"] < a_summary["min_run_mean_ms"]
        )
        benchmark_summary = {
            "schema": "output-bf16-benchmark-summary/v1",
            "schedule": schedule,
            "warmup_per_run": 10,
            "iterations_per_run": 100,
            "runs": benchmark_runs,
            "case_a": a_summary,
            "case_b": b_summary,
            "b_minus_a_total_mean_ms": (
                b_summary["mean_of_run_means_ms"]
                - a_summary["mean_of_run_means_ms"]
            ),
            "stable_benefit_strong_gate": stable_benefit,
            "rolling_output_fnv1a64": next(iter(aggregate_hashes)),
            "measured_frames_per_run": 100,
            "recommend_full_pipeline": stable_benefit,
        }
        write_json(RUN_ROOT / "microbench-summary.json", benchmark_summary)
        result["benchmark_status"] = "PASS"
        result["benchmark_summary"] = {
            "case_a": a_summary,
            "case_b": b_summary,
            "b_minus_a_total_mean_ms": benchmark_summary[
                "b_minus_a_total_mean_ms"
            ],
            "stable_benefit_strong_gate": stable_benefit,
            "recommend_full_pipeline": stable_benefit,
            "rolling_output_fnv1a64": benchmark_summary[
                "rolling_output_fnv1a64"
            ],
            "measured_frames_per_run": 100,
        }

        result["post_commands"] = {
            "temperature": run_remote(
                client,
                "post-temperature",
                "cat /sys/class/thermal/thermal_zone0/temp",
                30,
            ),
            "loadavg": run_remote(
                client, "post-loadavg", "cat /proc/loadavg", 30
            ),
            "ps": run_remote(client, "post-ps", "ps", 30),
            "file_nr": run_remote(
                client, "post-file-nr", "cat /proc/sys/fs/file-nr", 30
            ),
        }
        post_exits = {
            name: record["exit_status"]
            for name, record in result["post_commands"].items()
        }
        result["post_command_exits"] = post_exits
        leftover = [
            line
            for line in result["post_commands"]["ps"]["stdout"].splitlines()
            if suspicious_re.search(line)
        ]
        result["post_leftover_process_lines"] = leftover
        if any(status != 0 for status in post_exits.values()):
            result["status"] = "postflight_command_failed"
            return 13
        if leftover:
            result["status"] = "postflight_process_left"
            return 14

        result["status"] = "completed"
        return 0
    except Exception as error:
        result["status"] = "exception"
        result["exception"] = f"{type(error).__name__}: {error}"
        return 15
    finally:
        result["finished_local"] = now_local()
        if sftp is not None:
            sftp.close()
        client.close()
        write_json(RUN_ROOT / "board-run.json", result)


if __name__ == "__main__":
    raise SystemExit(main())
