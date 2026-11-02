"""Run the isolated RVV BF16 expansion test on the board."""

from __future__ import annotations

import base64
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import re
import time
from typing import Any

import paramiko


REPO = Path(r"D:\Robomaster code\drone")
STAGE = REPO / r"work/npu-aim-fps-20261103/output-bf16"
RUN_ROOT = STAGE / f"conversion-test-only-{dt.datetime.now().strftime('%Y%m%dT%H%M%S')}"
KNOWN_HOSTS = REPO / r"downloads\nano-ram-recovery/known_hosts"
HOST = "10.132.85.1"
EXPECTED_KNOWN_HOSTS = "7635cc51f0a6c2ac51a13b875d47369179587d008ea7c931b5f5847dd8b18ea1"
EXPECTED_FINGERPRINT = "SHA256:SlxnDOeQoFunLSOMW9tch6nRiAfVplHvDZpmRXuMOfQ"
EXPECTED_RUNTIME = "805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f"
PROTOTYPE = STAGE / "board-target/output_bf16_board_rvv_guard_coverage"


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


def main() -> int:
    RUN_ROOT.mkdir(parents=True, exist_ok=False)
    result: dict[str, Any] = {
        "schema": "output-bf16-rvv-guard-coverage-run/v1",
        "started_local": now_local(),
        "host": HOST,
        "local_run_root": str(RUN_ROOT),
        "prototype": str(PROTOTYPE),
        "prototype_bytes": PROTOTYPE.stat().st_size,
        "prototype_sha256": sha256(PROTOTYPE),
        "known_hosts_path": str(KNOWN_HOSTS),
        "known_hosts_sha256": sha256(KNOWN_HOSTS),
        "trusted_local_key_fingerprint": EXPECTED_FINGERPRINT,
        "trusted_local_key_fingerprint_matches": (
            sha256(KNOWN_HOSTS) == EXPECTED_KNOWN_HOSTS
        ),
        "remote_host_key_received": False,
        "remote_identity_verified": False,
        "ssh_connection_count": 0,
        "status": "starting",
    }
    if not result["trusted_local_key_fingerprint_matches"]:
        result["status"] = "failed_local_known_hosts"
        write_json(RUN_ROOT / "conversion-test-only.json", result)
        return 2

    remote_root = "/root/output-bf16-guard-" + dt.datetime.now().strftime(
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
        write_json(RUN_ROOT / "conversion-test-only.json", result)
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
            "ps": run_remote(client, "pre-ps", "ps", 30),
            "remote_absent": run_remote(
                client, "remote-absent", f"test ! -e {remote_root}", 30
            ),
        }
        if any(
            item["exit_status"] != 0
            for item in result["pre_commands"].values()
        ):
            result["status"] = "preflight_command_failed"
            return 5
        runtime_parts = result["pre_commands"]["runtime"]["stdout"].split()
        result["runtime_sha256"] = (
            runtime_parts[0].lower() if runtime_parts else None
        )
        if result["runtime_sha256"] != EXPECTED_RUNTIME:
            result["status"] = "runtime_mismatch"
            return 6
        suspicious = re.compile(
            r"output_bf16_board|two_model_preprocess|npu_forward_runner|"
            r"stream_capture|run_remote\.sh"
        )
        leftovers = [
            line
            for line in result["pre_commands"]["ps"]["stdout"].splitlines()
            if suspicious.search(line)
        ]
        result["pre_leftover_process_lines"] = leftovers
        if leftovers:
            result["status"] = "residual_inference_process"
            return 7

        sftp.mkdir(remote_root, mode=0o700)
        remote_binary = remote_root + "/output_bf16_board_rvv_guard_coverage"
        sftp.put(str(PROTOTYPE), remote_binary)
        sftp.chmod(remote_binary, 0o700)
        verify = run_remote(
            client, "uploaded-sha256", f"sha256sum {remote_binary}", 30
        )
        result["upload_verify"] = verify
        verify_parts = verify["stdout"].split()
        remote_hash = verify_parts[0].lower() if verify_parts else None
        result["uploaded_sha256"] = remote_hash
        if verify["exit_status"] != 0 or remote_hash != result["prototype_sha256"]:
            result["status"] = "upload_hash_mismatch"
            return 8

        remote_output = remote_root + "/conversion-test.json"
        conversion = run_remote(
            client,
            "conversion-test",
            f"{remote_binary} --mode conversion-test --output {remote_root}",
            300,
        )
        result["conversion_command"] = conversion
        local_report = RUN_ROOT / "conversion-test.json"
        sftp.get(remote_output, str(local_report))
        report = json.loads(local_report.read_text(encoding="utf-8"))
        result["conversion_report"] = {
            "path": str(local_report),
            "bytes": local_report.stat().st_size,
            "sha256": sha256(local_report),
            "content": report,
        }
        passed = bool(
            conversion["exit_status"] == 0
            and report.get("status") == "PASS"
            and report.get("exhaustive_bf16_patterns") == 65536
            and report.get("exhaustive_bit_diff") == 0
            and report.get("tail_bit_diff") == 0
            and report.get("guard_bit_diff") == 0
            and report.get("prefix_negative_detected") == 13
            and report.get("suffix_negative_detected") == 13
            and report.get("restore_guard_bit_diff") == 0
            and len(report.get("tail_cases", [])) == 13
            and all(
                bool(item.get("prefix_negative_detected"))
                and bool(item.get("suffix_negative_detected"))
                and item.get("restore_guard_bit_diff") == 0
                for item in report.get("tail_cases", [])
            )
        )
        result["conversion_status"] = "PASS" if passed else "FAIL"

        result["post_commands"] = {
            "temperature": run_remote(
                client,
                "post-temperature",
                "cat /sys/class/thermal/thermal_zone0/temp",
                30,
            ),
            "ps": run_remote(client, "post-ps", "ps", 30),
        }
        post_leftovers = [
            line
            for line in result["post_commands"]["ps"]["stdout"].splitlines()
            if suspicious.search(line)
        ]
        result["post_leftover_process_lines"] = post_leftovers
        if any(
            item["exit_status"] != 0
            for item in result["post_commands"].values()
        ):
            result["status"] = "postflight_command_failed"
            return 9
        if post_leftovers:
            result["status"] = "postflight_process_left"
            return 10
        result["status"] = "completed" if passed else "conversion_test_failed"
        return 0 if passed else 11
    except Exception as error:
        result["status"] = "exception"
        result["exception"] = f"{type(error).__name__}: {error}"
        return 12
    finally:
        result["finished_local"] = now_local()
        if sftp is not None:
            sftp.close()
        client.close()
        write_json(RUN_ROOT / "conversion-test-only.json", result)


if __name__ == "__main__":
    raise SystemExit(main())
