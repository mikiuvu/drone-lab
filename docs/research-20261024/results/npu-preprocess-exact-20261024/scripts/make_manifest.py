"""@file make_manifest.py
@brief 生成归档清单：归档文件 hash、被引用 build 产物 hash、输入帧 hash 与工具版本。

只记录路径与 hash，不复制 ONNX/npz/cvimodel 等二进制；复算时按 build 路径与 hash 取回原文件。
"""

import hashlib
import json
from pathlib import Path

REPO = Path(r"D:\Robomaster code\drone")
ARCHIVE = REPO / "docs" / "research-20261024" / "results" / "npu-preprocess-exact-20261024"
BUILD = REPO / "build"

BUILD_ARTIFACTS = [
    ("build/downloads/npu-models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx",
     "固定上游 ONNX（fp16 权重，输入 images FLOAT 1x3x480x640）"),
    ("build/npu-handoff/tpumlir/infantry_v8n_cv181x_BF16.cvimodel",
     "基线：外部 f32 输入的 BF16 cvimodel"),
    ("build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel",
     "现 CPU 侧契约：外部 bf16 输入（trunc(fp32(k/255)) 高 16 位）"),
    ("build/npu-preprocess-exact-20261024/infantry_v8n_uint8in.onnx",
     "变体 1 输入 ONNX：Cast/Equal(255)/Cast/Add/Mul(2^-8)"),
    ("build/npu-preprocess-exact-20261024/infantry_v8n_uint8in.mlir",
     "变体 1 顶层 MLIR：CompareConst(Equal,255) 链"),
    ("build/npu-preprocess-exact-20261024/relu/infantry_v8n_uint8in_relu.onnx",
     "变体 2/3 输入 ONNX：Cast/Sub(254)/Relu/Add/Mul(2^-8)"),
    ("build/npu-preprocess-exact-20261024/relu/infantry_v8n_uint8in_relu.mlir",
     "变体 2/3 顶层 MLIR：AddConst(-254, relu)/Add/MulConst(2^-8)"),
    ("build/npu-preprocess-exact-20261024/relu/infantry_v8n_cv181x_BF16_uint8in_relu.cvimodel",
     "变体 2 产物：默认部署，外部输入 f32"),
    ("build/npu-preprocess-exact-20261024/relu/infantry_v8n_cv181x_BF16_uint8in_relu_quantinput.cvimodel",
     "变体 3 产物：--quant_input，外部输入 bf16"),
    ("build/npu-preprocess-exact-20261024/relu/fused-identity/infantry_v8n_relu_fusedid.mlir",
     "变体 4 顶层 MLIR：恒等前处理（mean 0、scale 1）"),
    ("build/npu-preprocess-exact-20261024/relu/fused-identity/infantry_v8n_cv181x_BF16_relu_fusedid.cvimodel",
     "变体 4 产物：--fuse_preprocess --customization_format RGB_PLANAR，外部输入 ui8"),
    ("build/npu-preprocess-exact-20261024/relu/fused-identity/infantry_v8n_cv181x_BF16_relu_fusedid/final.mlir",
     "变体 4 lowering 后 MLIR"),
    ("build/npu-preprocess-exact-20261024/relu/infantry_v8n_cv181x_BF16_uint8in_relu/final.mlir",
     "变体 2 lowering 后 MLIR"),
    ("build/npu-preprocess-exact-20261024/relu/infantry_v8n_cv181x_BF16_uint8in_relu_quantinput/final.mlir",
     "变体 3 lowering 后 MLIR"),
]

VALIDATION_FRAMES = [
    "build/npu-handoff/tpumlir-opt-20261024/validation/frame_000006_rgb.bin",
    "build/npu-handoff/tpumlir-opt-20261024/validation/frame_000300_rgb.bin",
    "build/npu-handoff/tpumlir-opt-20261024/validation/frame_000700_rgb.bin",
    "build/npu-handoff/tpumlir-opt-20261024/validation/frame_001100_rgb.bin",
    "build/npu-handoff/tpumlir-opt-20261024/validation/frame_001400_rgb.bin",
    "build/npu-handoff/tpumlir-opt-20261024/validation/frame_001600_rgb.bin",
]

EXCLUDED = [
    ("build/npu-preprocess-exact-20261024/relu/fused-identity/compare_outputs.py",
     "共享内存视图未快照的比较器，产生无效结论"),
    ("build/npu-preprocess-exact-20261024/relu/fused-identity/compare-report.json",
     "由上述比较器生成，输出张量在另一次 forward 之后读取，不作为有效结果"),
    ("build/npu-preprocess-exact-20261024/relu/fused-identity/compare.log",
     "同上，保留在 build 内便于对照，不进入结论"),
]


def digest(path):
    hasher = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


def describe(relative, role=None):
    path = REPO / relative
    if not path.is_file():
        return {"path": relative, "role": role, "status": "missing"}
    entry = {"path": relative, "sha256": digest(path), "bytes": path.stat().st_size}
    if role:
        entry["role"] = role
    return entry


def main():
    archive_files = []
    for path in sorted(ARCHIVE.rglob("*")):
        if path.is_file() and path.name != "manifest.json":
            archive_files.append({
                "path": path.relative_to(ARCHIVE).as_posix(),
                "sha256": digest(path),
                "bytes": path.stat().st_size,
            })

    manifest = {
        "stage": "npu-preprocess-exact-20261024",
        "scope": "CV181x BF16 预处理融合可行性：主机侧生成/编译/对比，不连板",
        "toolchain": {
            "tpu_mlir_version": "v1.30.2-gecc9dd6-20260831",
            "tpu_mlir_upstream_commit": "ecc9dd6c32e79517807610c51a9bbfdd66c41029",
            "python_venv": "/home/devcontainers/tpumlir-venv",
            "runtime": "pyruntime_cvi x86 cmodel, version 1.4.0, platform cv181x",
            "deploy_flags": {
                "variants_1_2_3": "--chip cv181x --quantize BF16",
                "variant_4": "--chip cv181x --quantize BF16 --fuse_preprocess --customization_format RGB_PLANAR",
            },
        },
        "inputs": {
            "upstream_onnx": describe("build/downloads/npu-models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx"),
            "validation_frames": [describe(frame) for frame in VALIDATION_FRAMES],
            "input_tensor": "1x3x480x640，RGB，NCHW；帧文件为 HWC RGB8，共 921600 字节",
            "compare_inputs": "6 个真实帧（HWC->NCHW）加 1 个 NCHW 全 256 值扫描",
        },
        "build_artifacts": [describe(path, role) for path, role in BUILD_ARTIFACTS],
        "archive_files": archive_files,
        "excluded": [describe(path, reason) for path, reason in EXCLUDED],
        "not_archived": [
            "ONNX/npz/cvimodel 等二进制按 build 路径与上表 hash 取回，不进入归档",
        ],
    }
    target = ARCHIVE / "manifest.json"
    target.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    missing = [item["path"] for item in manifest["build_artifacts"] if item.get("status") == "missing"]
    print("archive files:", len(archive_files))
    print("missing build artifacts:", missing)
    print("wrote", target)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
