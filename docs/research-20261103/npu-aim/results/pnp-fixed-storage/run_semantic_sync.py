#!/usr/bin/env python3
"""Run the reviewed seven-frame worker probe with the fixed-storage A/B binaries."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shlex
import time

import paramiko


ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[4]
HOST = "10.132.85.1"
KNOWN_HOSTS = REPO / "downloads/nano-ram-recovery/known_hosts"
MODEL = REPO / "work/npu-aim-fps-20261102/npu-forward-strategy1/build/infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel"
CONFIG = Path(r"D:\Robomaster code\drone\work\npu-aim-fps-20261103\pnp-audit\full-pipeline\session-fixed-storage-20261103T054346\npu-control-slots1.json")
FRAMES = [
    REPO / f"work/npu-aim-fps-20261101/fixture/frame_{frame:06d}.ppm"
    for frame in (6, 300, 700, 842, 1100, 1400, 1600)
]
BINARIES = {
    "control": ROOT / "worker_frame_probe_body.control",
    "candidate": ROOT / "worker_frame_probe_body.candidate",
}
REMOTE = "/root/npu-pnp-semantic-20261103T055244"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run(client: paramiko.SSHClient, command: str, timeout: int = 30) -> dict:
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


def main() -> int:
    paths = {
        "control_binary": BINARIES["control"],
        "candidate_binary": BINARIES["candidate"],
        "model": MODEL,
        "source_config": CONFIG,
        **{f"frame_{frame.stem}": frame for frame in FRAMES},
    }
    receipt: dict[str, object] = {
        "schema": 1,
        "status": "running",
        "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "host": HOST,
        "remote_dir": REMOTE,
        "known_hosts": {
            "path": str(KNOWN_HOSTS),
            "bytes": KNOWN_HOSTS.stat().st_size,
            "sha256": sha256(KNOWN_HOSTS),
        },
        "inputs": {
            name: {
                "path": str(path),
                "bytes": path.stat().st_size,
                "sha256": sha256(path),
            }
            for name, path in paths.items()
        },
        "runs": [],
        "cleanup": {},
    }
    receipt_path = ROOT / "semantic-sync-receipt.json"
    receipt_path.write_text(
        json.dumps(receipt, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    document = json.loads(CONFIG.read_text(encoding="utf-8"))
    document["companion"]["vision"]["npu"]["model_path"] = f"{REMOTE}/model-c.cvimodel"
    document["companion"]["vision"]["npu"]["pipeline_slots"] = 1
    remote_config = ROOT / "npu-semantic-slots1.json"
    remote_config.write_text(
        json.dumps(document, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    receipt["remote_config"] = {
        "path": str(remote_config),
        "bytes": remote_config.stat().st_size,
        "sha256": sha256(remote_config),
    }

    client = paramiko.SSHClient()
    try:
        client.load_host_keys(str(KNOWN_HOSTS))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        client.connect(
            HOST,
            username="root",
            password=os.environ.get("NANO_SSH_PASSWORD", "root"),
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
        identity = run(client, "uname -a")
        if identity["exit_status"] != 0:
            raise RuntimeError(f"uname failed: {identity}")
        receipt["identity"] = identity
        preflight = run(client, "ps")
        if preflight["exit_status"] != 0:
            raise RuntimeError(f"ps failed: {preflight}")
        receipt["preflight"] = preflight
        create = run(client, f"mkdir -m 0700 {shlex.quote(REMOTE)} && mkdir -m 0700 {shlex.quote(REMOTE + '/frames')}")
        if create["exit_status"] != 0:
            raise RuntimeError(f"remote mkdir failed: {create}")
        receipt["create_remote"] = create

        sftp = client.open_sftp()
        try:
            uploads = [
                (BINARIES["control"], f"{REMOTE}/worker_frame_probe_body.control", "0700"),
                (BINARIES["candidate"], f"{REMOTE}/worker_frame_probe_body.candidate", "0700"),
                (MODEL, f"{REMOTE}/model-c.cvimodel", "0600"),
                (remote_config, f"{REMOTE}/npu-semantic-slots1.json", "0600"),
            ]
            uploads.extend(
                (frame, f"{REMOTE}/frames/{frame.name}", "0600") for frame in FRAMES
            )
            for local, remote, mode in uploads:
                sftp.put(str(local), remote)
                sftp.chmod(remote, int(mode, 8))
            receipt["uploads"] = [
                {
                    "local": str(local),
                    "remote": remote,
                    "local_sha256": sha256(local),
                    "bytes": local.stat().st_size,
                }
                for local, remote, _mode in uploads
            ]
        finally:
            sftp.close()

        remote_paths = [f"{REMOTE}/worker_frame_probe_body.control", f"{REMOTE}/worker_frame_probe_body.candidate", f"{REMOTE}/model-c.cvimodel", f"{REMOTE}/npu-semantic-slots1.json"] + [f"{REMOTE}/frames/{frame.name}" for frame in FRAMES]
        hash_check = run(client, "sha256sum " + " ".join(shlex.quote(path) for path in remote_paths), timeout=60)
        if hash_check["exit_status"] != 0:
            raise RuntimeError(f"remote hash check failed: {hash_check}")
        remote_hashes = {}
        for line in hash_check["stdout"].splitlines():
            digest, path = line.split(maxsplit=1)
            remote_hashes[path] = digest
        expected_remote = {
            f"{REMOTE}/worker_frame_probe_body.control": receipt["inputs"]["control_binary"]["sha256"],
            f"{REMOTE}/worker_frame_probe_body.candidate": receipt["inputs"]["candidate_binary"]["sha256"],
            f"{REMOTE}/model-c.cvimodel": receipt["inputs"]["model"]["sha256"],
            f"{REMOTE}/npu-semantic-slots1.json": receipt["remote_config"]["sha256"],
            **{
                f"{REMOTE}/frames/{frame.name}": receipt["inputs"][f"frame_{frame.stem}"]["sha256"]
                for frame in FRAMES
            },
        }
        if remote_hashes != expected_remote:
            raise RuntimeError("remote input hash mismatch")
        receipt["remote_hash_check"] = hash_check

        for case, local_binary in BINARIES.items():
            remote_binary = f"{REMOTE}/worker_frame_probe_body.{case}"
            remote_output = f"{REMOTE}/{case}.json"
            command = (
                "env LD_LIBRARY_PATH=/usr/lib:/usr/bin/lib "
                f"{shlex.quote(remote_binary)} --npu-config {shlex.quote(REMOTE + '/npu-semantic-slots1.json')} "
                f"--frames-dir {shlex.quote(REMOTE + '/frames')} --output {shlex.quote(remote_output)} "
                "--burst-frames 30"
            )
            result = run(client, command, timeout=90)
            receipt["runs"].append({"case": case, **result})
            local_output = ROOT / f"{case}.json"
            if result["exit_status"] == 0:
                sftp = client.open_sftp()
                try:
                    sftp.get(remote_output, str(local_output))
                finally:
                    sftp.close()
                receipt["runs"][-1]["local_output"] = {
                    "path": str(local_output),
                    "bytes": local_output.stat().st_size,
                    "sha256": sha256(local_output),
                }
            receipt_path.write_text(
                json.dumps(receipt, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            if result["exit_status"] != 0:
                raise RuntimeError(f"{case} failed with exit {result['exit_status']}")

        cleanup = run(client, f"rm -rf {shlex.quote(REMOTE)}")
        receipt["cleanup"] = cleanup
        receipt["status"] = "complete" if cleanup["exit_status"] == 0 else "cleanup_failed"
    except Exception as error:
        receipt["status"] = "failed"
        receipt["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        receipt["finished"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        receipt_path.write_text(
            json.dumps(receipt, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
