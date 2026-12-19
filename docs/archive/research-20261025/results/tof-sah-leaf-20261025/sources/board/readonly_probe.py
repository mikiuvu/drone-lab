"""两次有界 SSH banner 检查；连接恢复后只取回现存回放证据。"""
import json
import os
import socket
import stat
import time
from pathlib import Path

import paramiko
from run_map_ab import instance_processes
from run_board_localization import DEFAULT_KNOWN_HOSTS, run, verify_remote_matches_local

HERE = Path(__file__).resolve().parent
OUTPUT = HERE / ("readonly-" + time.strftime("%Y%m%d-%H%M%S"))
OUTPUT.mkdir()
evidence = {"attempts": [], "remote_directories": [], "device": {}, "ssh_authenticated": False}
try:
    for index in range(2):
        if index:
            time.sleep(15)
        record = {"index": index, "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "raw_bytes": 0}
        evidence["attempts"].append(record)
        started = time.monotonic()
        sock = None
        client = None
        try:
            sock = socket.create_connection(("10.132.85.1", 22), timeout=5)
            record["tcp_connected_ms"] = (time.monotonic() - started) * 1000
            record["local"] = sock.getsockname()
            record["peer"] = sock.getpeername()
            banner = sock.recv(4096, socket.MSG_PEEK)
            record.update(raw_bytes=len(banner), raw_hex=banner.hex(),
                          raw_text=banner.decode("ascii", "replace"), eof=(banner == b""))
            record["banner_elapsed_ms"] = (time.monotonic() - started) * 1000
            if not banner:
                continue
            client = paramiko.SSHClient()
            client.load_host_keys(str(DEFAULT_KNOWN_HOSTS))
            client.set_missing_host_key_policy(paramiko.RejectPolicy())
            client.connect("10.132.85.1", username="root", password=os.environ.get("NANO_SSH_PASSWORD", "root"),
                           sock=sock, timeout=5, banner_timeout=8, auth_timeout=8,
                           look_for_keys=False, allow_agent=False)
            evidence["ssh_authenticated"] = True
            for name, command in {
                "boot_id": "cat /proc/sys/kernel/random/boot_id",
                "meminfo": "cat /proc/meminfo",
                "root_mount": "cat /proc/mounts",
                "root_space": "df -k /root",
                "uptime": "cat /proc/uptime",
                "thermal": "cat /sys/class/thermal/thermal_zone0/temp",
                "free": "free -k",
            }.items():
                out, err, status = run(client, command, timeout=15)
                evidence["device"][name] = {"stdout": out, "stderr": err, "exit_status": status}
            with client.open_sftp() as sftp:
                for entry in sftp.listdir_attr("/root/board-map-ab"):
                    if not stat.S_ISDIR(entry.st_mode) or not entry.filename.startswith("sah4-"):
                        continue
                    remote = "/root/board-map-ab/" + entry.filename
                    item = {"remote": remote, "processes": instance_processes(client, remote), "entries": [], "files": {}}
                    evidence["remote_directories"].append(item)
                    for f in sftp.listdir_attr(remote):
                        item["entries"].append({"name": f.filename, "bytes": f.st_size, "mtime": f.st_mtime})
                        if stat.S_ISREG(f.st_mode) and f.filename.startswith(("result_", "events_", "stdout", "stderr", "status", "exit")):
                            target = OUTPUT / entry.filename / f.filename
                            target.parent.mkdir(exist_ok=True)
                            sftp.get(remote + "/" + f.filename, str(target))
                            item["files"][f.filename] = verify_remote_matches_local(client, remote + "/" + f.filename, target)
            break
        except Exception as exc:
            record["error"] = type(exc).__name__ + ": " + str(exc)
        finally:
            record["total_elapsed_ms"] = (time.monotonic() - started) * 1000
            if client:
                client.close()
            if sock:
                sock.close()
            print(json.dumps(record), flush=True)
finally:
    (OUTPUT / "manifest.json").write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
    print("manifest", OUTPUT / "manifest.json", flush=True)
