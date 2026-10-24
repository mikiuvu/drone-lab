"""恢复现存板端回放文件和设备状态，不执行回放。"""
import json
import os
import stat
import sys
import time
from pathlib import Path

import paramiko

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_map_ab import instance_processes
sys.path.insert(0, str(HERE.parents[2] / "scripts"))
from run_board_localization import DEFAULT_KNOWN_HOSTS, run, sha256, verify_remote_matches_local

output = HERE / ("recovery-" + time.strftime("%Y%m%d-%H%M%S"))
output.mkdir()
manifest = {"measurement_source": "fixed-image/simulation replay", "failed": True,
            "recovery_driver_sha256": sha256(Path(__file__)), "probes": {}, "directories": []}
client = paramiko.SSHClient()
try:
    client.load_host_keys(str(DEFAULT_KNOWN_HOSTS))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    client.connect("10.132.85.1", username="root", password=os.environ.get("NANO_SSH_PASSWORD", "root"),
                   timeout=10, banner_timeout=15, auth_timeout=15, look_for_keys=False, allow_agent=False)
    for name, command in {
        "boot_id": "cat /proc/sys/kernel/random/boot_id",
        "uptime": "cat /proc/uptime",
        "meminfo": "cat /proc/meminfo",
        "thermal": "cat /sys/class/thermal/thermal_zone0/temp",
        "free": "free -k",
        "original_probe": "cat /proc/sys/kernel/random/boot_id; cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null; free -k | head -2",
        "kernel_tail": "dmesg | tail -60",
    }.items():
        out, err, status = run(client, command, timeout=30)
        manifest["probes"][name] = {"command": command, "stdout": out, "stderr": err, "exit_status": status}
        print(name, "status", status, out[:160].strip(), flush=True)
    with client.open_sftp() as sftp:
        for directory in sftp.listdir_attr("/root/board-map-ab"):
            if not stat.S_ISDIR(directory.st_mode):
                continue
            remote = "/root/board-map-ab/" + directory.filename
            record = {"remote": remote, "entries": [], "files": {},
                      "instance_processes": instance_processes(client, remote),
                      "actual_exit_status": None,
                      "exit_evidence": "Original driver did not persist SSH exit status or stdout before after-probe failure."}
            manifest["directories"].append(record)
            for entry in sftp.listdir_attr(remote):
                name = entry.filename
                record["entries"].append({"name": name, "bytes": entry.st_size, "mtime": entry.st_mtime})
                if stat.S_ISREG(entry.st_mode) and (name.startswith(("result_", "events_", "stdout", "stderr", "exit", "status"))):
                    target = output / directory.filename / name
                    target.parent.mkdir(exist_ok=True)
                    sftp.get(remote + "/" + name, str(target))
                    record["files"][name] = verify_remote_matches_local(client, remote + "/" + name, target)
                    if name.startswith("result_"):
                        record["files"][name]["result"] = json.loads(target.read_text(encoding="utf-8"))
                    print("recovered", remote + "/" + name, entry.st_size, flush=True)
    manifest["failed"] = False
except Exception as exc:
    manifest["error"] = type(exc).__name__ + ": " + str(exc)
    raise
finally:
    try:
        client.close()
    finally:
        (output / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print("manifest", output / "manifest.json", flush=True)
