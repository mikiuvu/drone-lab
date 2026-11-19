"""持续监听并重试 LicheeRV Nano USB 烧录。

该工具只负责单实例重试和日志，不控制电脑 USB 端口供电。
若板卡在 FIP 阶段锁死，仍需要外部可控电源或人工断电复位。
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tool-dir", type=Path, default=Path("downloads/nano-usb-flash"))
    parser.add_argument("--image-dir", type=Path, default=Path("downloads/nano-usb-flash"))
    parser.add_argument("--driver", choices=("serial", "libusb"), default="serial")
    parser.add_argument("--retry-delay", type=float, default=2.0)
    parser.add_argument("--max-attempts", type=int, default=0, help="0 means retry forever")
    args = parser.parse_args()

    root = Path(__file__).resolve().parents[1]
    tool_dir = (root / args.tool_dir).resolve() if not args.tool_dir.is_absolute() else args.tool_dir
    image_dir = (root / args.image_dir).resolve() if not args.image_dir.is_absolute() else args.image_dir
    launcher = tool_dir / "cv181x_dl.py"
    if not launcher.is_file():
        raise SystemExit(f"USB downloader not found: {launcher}")

    flag = "--" + args.driver
    attempt = 0
    while args.max_attempts == 0 or attempt < args.max_attempts:
        attempt += 1
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        print(f"[{started}] USB flash attempt {attempt}", flush=True)
        command = [sys.executable, str(launcher), flag, "--image_dir", str(image_dir)]
        result = subprocess.run(command, cwd=tool_dir)
        if result.returncode == 0:
            print("USB flash completed", flush=True)
            return 0
        print(f"USB flash attempt failed with exit code {result.returncode}; retrying", flush=True)
        time.sleep(max(0.2, args.retry_delay))
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
