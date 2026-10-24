"""@file build_npu_runner.py
@brief 交叉编译板端常驻 NPU 前向 runner，并按需获取固定 commit 的 CVITEK 运行头文件。
@note 编译器取自 config/toolchain.json；头文件来自 tpu-mlir tag v1.30.2，下载后校验 SHA256。
"""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
DISTRO = "Ubuntu-22.04"

TPUMLIR_COMMIT = "ecc9dd6c32e79517807610c51a9bbfdd66c41029"
TPUMLIR_RAW = f"https://raw.githubusercontent.com/sophgo/tpu-mlir/{TPUMLIR_COMMIT}/third_party/CV18xx/include"
HEADERS = {
    "cviruntime.h": "2de3d90c64b0e450ddbd7a9b78f0c322dee53d55734e9881c2ffe78eabe9aef1",
    "cvitpu_debug.h": "7a32bb7298a0ff7998b9e6d08c62ef9539a18838dbf1400fbc8264a63a7be212",
}


def wsl(*args, check=True):
    return subprocess.run(["wsl", "-d", DISTRO, "--exec", *map(str, args)],
                          check=check, capture_output=True)


def to_wsl(path):
    return wsl("wslpath", "-a", str(path)).stdout.decode("utf-8").strip()


def ensure_headers(target):
    target.mkdir(parents=True, exist_ok=True)
    for name, expected in HEADERS.items():
        path = target / name
        if path.is_file():
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest == expected:
                continue
        request = urllib.request.Request(f"{TPUMLIR_RAW}/{name}",
                                         headers={"User-Agent": "codex-npu-build/1.0"})
        with urllib.request.urlopen(request, timeout=120) as response:
            path.write_bytes(response.read())
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if digest != expected:
            raise RuntimeError(f"{name} SHA256 mismatch: {digest}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path,
                        default=ROOT / "build/npu-handoff/tpumlir")
    parser.add_argument("--include-dir", type=Path,
                        default=ROOT / "build/npu-handoff/tpumlir/include")
    args = parser.parse_args()

    ensure_headers(args.include_dir)

    compiler = json.loads((ROOT / "config/toolchain.json").read_text(encoding="utf-8-sig"))["compiler"]
    compiler = compiler.removesuffix("gcc") + "g++"

    args.output_dir.mkdir(parents=True, exist_ok=True)
    output = args.output_dir / "npu_forward_runner"
    source = to_wsl(ROOT / "simulation/research/npu_forward_runner.cpp")
    runtime = to_wsl(ROOT / "simulation/research/npu_runtime.cpp")
    decode = to_wsl(ROOT / "simulation/research/npu_armor_decode.cpp")
    include = to_wsl(args.include_dir)
    research = to_wsl(ROOT / "simulation/research")
    target = to_wsl(output)

    wsl(compiler, "-std=c++17", "-O2", "-Wall", "-Wextra",
        "-I" + include, "-I" + research,
        source, runtime, decode, "-o", target, "-Wl,-rpath,/usr/bin/lib")
    print(wsl("file", target).stdout.decode("utf-8").strip())
    digest = hashlib.sha256(output.read_bytes()).hexdigest()
    print(f"binary={output}")
    print(f"bytes={output.stat().st_size}")
    print(f"sha256={digest}")


if __name__ == "__main__":
    main()
