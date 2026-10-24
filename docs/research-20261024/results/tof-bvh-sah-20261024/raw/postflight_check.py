"""板端收尾核验：确认无遗留进程、报告磁盘与临时目录占用。只读，不修改板端数据。"""
import os
import sys
from pathlib import Path

import paramiko

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from run_board_localization import DEFAULT_KNOWN_HOSTS, run  # noqa: E402

client = paramiko.SSHClient()
client.load_host_keys(str(DEFAULT_KNOWN_HOSTS))
client.set_missing_host_key_policy(paramiko.RejectPolicy())
client.connect("10.132.85.1", username="root",
               password=os.environ.get("NANO_SSH_PASSWORD", "root"),
               timeout=10, banner_timeout=15, auth_timeout=15,
               look_for_keys=False, allow_agent=False)
try:
    out, err, status = run(client, "ps -ef | grep -E 'board_localization|npu_forward' | grep -v grep | wc -l")
    print("leftover_procs:", out.strip(), "rc:", status)
    out, err, status = run(client, "df -h /root | tail -1")
    print("root_df:", out.strip())
    out, err, status = run(client, "ls -1 /root/board-coexistence 2>/dev/null | wc -l; "
                                  "ls -1 /root/tof-ray-prefilter 2>/dev/null | wc -l; "
                                  "du -sh /root/board-coexistence /root/tof-ray-prefilter 2>/dev/null")
    print("dirs_and_usage:\n" + out.strip())
finally:
    client.close()
