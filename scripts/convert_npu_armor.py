"""@file convert_npu_armor.py
@brief 把固定 commit 的上游装甲 ONNX 转换为 LicheeRV Nano（cv181x）可用的 cvimodel。
@note 使用官方 TPU-MLIR；转换在 WSL 的 tpu-mlir venv 中执行，输入文件按 SHA256 校验。
"""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
DISTRO = "Ubuntu-22.04"

UPSTREAM_COMMIT = "ccb5dfe09696edeea445ffb8f99adaa7c383ec3a"
UPSTREAM_RAW = f"https://raw.githubusercontent.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models/{UPSTREAM_COMMIT}"
ONNX_NAME = "Infantry-v8n-fp16-20260726-D1.8w-B16.onnx"
ONNX_URL = f"{UPSTREAM_RAW}/%E6%89%80%E6%9C%89%E6%A8%A1%E5%9E%8B/onnx/{ONNX_NAME}"
ONNX_SHA256 = "8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e"
VIDEO_NAME = "armor_plates.mp4"
VIDEO_URL = f"{UPSTREAM_RAW}/%E6%B5%8B%E8%AF%95%E8%A7%86%E9%A2%91/%E8%A3%85%E7%94%B2%E6%9D%BF.mp4"
VIDEO_SHA256 = "a1e2f8ba8aeed2843bd5e6b6aa6f75aab7089eb061dc8baf0eee2c904c4e8c1d"

QUANTIZE_TABLE = """# op_name   quantize_mode
/model.22/Sigmoid_output_0_Sigmoid BF16
/model.22/Sigmoid_1_output_0_Sigmoid BF16
/model.22/Concat_output_0_Concat BF16
/model.22/Concat_1_output_0_Concat BF16
/model.22/Concat_2_output_0_Concat BF16
graph_output_cast_0_Concat BF16
"""


def fetch(url, path, expected):
    if path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == expected:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    request = urllib.request.Request(url, headers={"User-Agent": "codex-npu-convert/1.0"})
    with urllib.request.urlopen(request, timeout=600) as response:
        path.write_bytes(response.read())
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != expected:
        raise RuntimeError(f"{path.name} SHA256 mismatch: {digest}")


def wsl(*args, check=True):
    return subprocess.run(["wsl", "-d", DISTRO, "--exec", *map(str, args)],
                          check=check, capture_output=True)


def to_wsl(path):
    return wsl("wslpath", "-a", str(path)).stdout.decode("utf-8").strip()


def resolve_venv_python(requested):
    """把 ~ 展开为 WSL 用户主目录下的绝对路径，避免 --exec 下不展开波浪号。"""
    if requested.startswith("/"):
        return requested
    result = subprocess.run(
        ["wsl", "-d", DISTRO, "--exec", "python3", "-c",
         "import os,sys;print(os.path.expanduser(sys.argv[1]))", requested],
        check=True, capture_output=True)
    return result.stdout.decode("utf-8").strip()


def run_tool(venv_python, tool, work, arguments):
    result = subprocess.run(
        ["wsl", "-d", DISTRO, "--cd", work, "--exec", venv_python, tool, *arguments],
        capture_output=True)
    if result.returncode != 0:
        raise RuntimeError(result.stdout.decode("utf-8", "replace")[-4000:]
                           + result.stderr.decode("utf-8", "replace")[-4000:])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--venv-python", default="~/tpumlir-venv/bin/python")
    parser.add_argument("--download-dir", type=Path, default=ROOT / "build/downloads/npu-models")
    parser.add_argument("--work-dir", type=Path, default=ROOT / "build/npu-handoff/tpumlir")
    parser.add_argument("--variants", default="bf16",
                        help="默认只产出 BF16；bf16in 为 native bf16 输入候选，"
                             "INT8 与 int8q 为研究选项，均需显式指定")
    args = parser.parse_args()

    onnx = args.download_dir / ONNX_NAME
    video = args.download_dir / VIDEO_NAME
    fetch(ONNX_URL, onnx, ONNX_SHA256)
    fetch(VIDEO_URL, video, VIDEO_SHA256)

    venv_python = resolve_venv_python(args.venv_python)
    venv_bin = venv_python.rsplit("/", 1)[0]
    work = to_wsl(args.work_dir)
    args.work_dir.mkdir(parents=True, exist_ok=True)
    (args.work_dir / "int8_head_bf16_qtable.txt").write_text(QUANTIZE_TABLE, encoding="utf-8")

    print("=== datasets ===")
    subprocess.run(["wsl", "-d", DISTRO, "--exec", venv_python,
                    to_wsl(ROOT / "scripts/npu_armor_datasets.py"),
                    "--repo-root", to_wsl(ROOT),
                    "--video", to_wsl(video),
                    "--onnx", to_wsl(onnx),
                    "--work-dir", work], check=True)

    mlir = "infantry_v8n.mlir"
    cali_table = "infantry_v8n_cv181x_cali_table"
    variants = [item.strip() for item in args.variants.split(",") if item.strip()]

    print("=== model_transform ===")
    run_tool(venv_python, f"{venv_bin}/model_transform", work, [
        "--model_name", "infantry_v8n", "--model_def", to_wsl(onnx),
        "--input_shapes", "[[1,3,480,640]]", "--input_types", "float32",
        "--mlir", mlir])

    if any(item.startswith("int8") for item in variants):
        print("=== run_calibration ===")
        run_tool(venv_python, f"{venv_bin}/run_calibration", work, [
            mlir, "--dataset", "calibration", "--input_num", "64",
            "--chip", "cv181x", "--cali_method", "kl", "-o", cali_table])

    outputs = {}
    for variant in variants:
        print(f"=== model_deploy {variant} ===")
        variant_dir = args.work_dir
        variant_work = work
        if variant == "bf16":
            model = "infantry_v8n_cv181x_BF16.cvimodel"
            arguments = ["--mlir", mlir, "--chip", "cv181x",
                         "--quantize", "BF16", "--model", model]
        elif variant == "bf16in":
            # native bf16 输入：去掉图首 f32→bf16 cast，由调用方按截断规则直接给出 bf16。
            # 单独目录构建，避免与 bf16 的中间文件、layer group 缓存互相影响。
            variant_dir = args.work_dir / "quantinput"
            variant_dir.mkdir(parents=True, exist_ok=True)
            for name in (mlir, "infantry_v8n_top_f32_all_weight.npz"):
                (variant_dir / name).write_bytes((args.work_dir / name).read_bytes())
            variant_work = to_wsl(variant_dir)
            model = "infantry_v8n_cv181x_BF16_quantinput.cvimodel"
            arguments = ["--mlir", mlir, "--chip", "cv181x",
                         "--quantize", "BF16", "--quant_input", "--model", model]
        elif variant == "int8":
            model = "infantry_v8n_cv181x_INT8.cvimodel"
            arguments = ["--mlir", mlir, "--chip", "cv181x", "--quantize", "INT8",
                         "--calibration_table", cali_table, "--model", model]
        elif variant == "int8q":
            model = "infantry_v8n_cv181x_INT8_qtable.cvimodel"
            arguments = ["--mlir", mlir, "--chip", "cv181x", "--quantize", "INT8",
                         "--calibration_table", cali_table,
                         "--quantize_table", "int8_head_bf16_qtable.txt", "--model", model]
        else:
            raise SystemExit(f"unknown variant {variant}")
        run_tool(venv_python, f"{venv_bin}/model_deploy", variant_work, arguments)

        path = variant_dir / model
        outputs[variant] = {
            "path": str(path),
            "bytes": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        }

    report = {"upstream_commit": UPSTREAM_COMMIT, "onnx": {"path": str(onnx),
              "sha256": ONNX_SHA256}, "video": {"path": str(video), "sha256": VIDEO_SHA256},
              "variants": outputs}
    (args.work_dir / "conversion-report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
