"""@file make_evidence.py
@brief 生成 docs/research-20261024/npu-normalization-isolation-evidence.json：
       汇总本轮输入、变体、结论与归档文件哈希。

所有哈希与字节数在运行时从磁盘计算，避免手写误差；结论字段来自实际比较报告。
"""

import argparse
import hashlib
import json
import os
import re
from pathlib import Path


DRIVE_RE = re.compile(r"^([A-Za-z]):[\\/](.*)$")
REPO_TEXT = r"D:\Robomaster code\drone"


def to_local(path):
    """WSL/Linux 下把 D:\\... 映射到 /mnt/d/...；Windows 下原样返回。"""
    text = str(path)
    if os.name != "nt":
        match = DRIVE_RE.match(text)
        if match:
            return "/mnt/%s/%s" % (match.group(1).lower(), match.group(2).replace("\\", "/"))
    return text


def sha256(path):
    digest = hashlib.sha256()
    with open(to_local(path), "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def repo_relative(path):
    """绝对路径转仓库相对路径（正斜杠），与上一轮 manifest 的写法一致。"""
    text = str(path).replace("\\", "/")
    prefix = REPO_TEXT.replace("\\", "/") + "/"
    return text[len(prefix):] if text.startswith(prefix) else text


def record(path, role=None, display=None):
    path = Path(path)
    entry = {"path": display if display is not None else repo_relative(path),
             "sha256": sha256(path), "bytes": os.path.getsize(to_local(path))}
    if role:
        entry["role"] = role
    return entry


def archive_files(root):
    """归档文件按归档根目录的相对路径登记。"""
    local = Path(to_local(root))
    return [{"path": path.relative_to(local).as_posix(),
             "sha256": sha256(path), "bytes": path.stat().st_size}
            for path in sorted(local.rglob("*")) if path.is_file()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path)
    parser.add_argument("--archive", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    build = args.build

    evidence = {
        "stage": "npu-normalization-isolation-20261024",
        "scope": "CV181x BF16 归一化链隔离：preprocess-only 逐值定位偏差，单一候选修复，主机侧比较，不连板",
        "toolchain": {
            "tpu_mlir_version": "v1.30.2-gecc9dd6-20260831",
            "tpu_mlir_upstream_commit": "ecc9dd6c32e79517807610c51a9bbfdd66c41029",
            "python_venv": "/home/devcontainers/tpumlir-venv",
            "runtime": "pyruntime_cvi x86 cmodel, version 1.4.0, platform cv181x",
            "deploy_flags": "--chip cv181x --quantize BF16 --fuse_preprocess --customization_format RGB_PLANAR",
            "transform_flags": "--pixel_format rgb --channel_format nchw --mean 0,0,0 --scale 1,1,1",
        },
        "inputs": {
            "upstream_onnx": record(
                r"D:\Robomaster code\drone\build\downloads\npu-models\Infantry-v8n-fp16-20260726-D1.8w-B16.onnx",
                "固定上游 ONNX"),
            "validation_frames": [
                record(Path(r"D:\Robomaster code\drone\build\npu-handoff\tpumlir-opt-20261024\validation")
                       / ("frame_%06d_rgb.bin" % index))
                for index in (6, 300, 700, 1100, 1400, 1600)
            ],
            "current_contract_model": record(
                r"D:\Robomaster code\drone\build\npu-handoff\tpumlir-opt-20261024\quantinput\infantry_v8n_cv181x_BF16_quantinput.cvimodel",
                "现 CPU 侧契约：外部 bf16 输入 trunc_bf16(fp32(k/255))"),
            "previous_candidate_model": record(
                r"D:\Robomaster code\drone\build\npu-preprocess-exact-20261024\relu\fused-identity\infantry_v8n_cv181x_BF16_relu_fusedid.cvimodel",
                "上一轮候选：MulConst 被 lower 成 tpu.LutBF16(slope)"),
        },
        "variants": [
            {
                "name": "prep-only-lut",
                "role": "隔离对照：仅归一化链，末端 MulConst(2^-8)，与上一轮候选同构图",
                "onnx": record(build / "prep_only.onnx"),
                "cvimodel": record(build / "prep_only_fusedid_cv181x_bf16.cvimodel"),
                "io": {"input": "images_raw u8 921600", "output": "scaled_input_Mul_f32 f32 921600"},
                "lowered_chain": "Cast(u8->bf16) -> Conv2D(identity) -> Add(-254,relu) -> Add -> tpu.LutBF16(slope,const_val=2^-8,min_range=-15,max_range=15) -> Cast(f32)",
                "result": {
                    "cases": 1,
                    "elements": 921600,
                    "bit_diff": 446400,
                    "nonfinite": 0,
                    "max_abs_diff": 0.0078125,
                    "first_deviation_k": 3,
                    "mismatched_k": 124,
                    "exact_k": 132,
                    "f32_bit_delta_histogram": {"65536": 119, "131072": 5},
                    "verdict": "FAIL",
                },
            },
            {
                "name": "prep-only-dwconv",
                "role": "候选修复：末端 MulConst 换成显式 1x1 depthwise Conv(group=3, weight=2^-8, bias=0)",
                "onnx": record(build / "prep_only_dwconv.onnx"),
                "cvimodel": record(build / "prep_only_dwconv_cv181x_bf16.cvimodel"),
                "io": {"input": "images_raw u8 921600", "output": "scaled_input_Conv_f32 f32 921600"},
                "lowered_chain": "Cast(u8->bf16) -> Conv2D(identity) -> Add(-254,relu) -> Add -> tpu.Conv2D(group=3,1x1,weight=2^-8) -> Cast(f32)",
                "result": {
                    "cases": 1,
                    "elements": 921600,
                    "bit_diff": 0,
                    "nonfinite": 0,
                    "max_abs_diff": 0.0,
                    "first_deviation_k": None,
                    "verdict": "PASS",
                },
            },
            {
                "name": "full-cnn-dwconv",
                "role": "完整 CNN 候选：同修复接到原网络前，与现 BF16_quantinput 契约比较",
                "onnx": record(build / "infantry_v8n_uint8in_dwconv.onnx"),
                "cvimodel": record(build / "infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel"),
                "io": {"input": "images_raw u8 921600",
                       "output": "graph_output_cast_0_Concat_f32 f32 132300"},
                "reference": "build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel",
                "result": {
                    "cases": 7,
                    "case_names": ["frame_000006_rgb.bin", "frame_000300_rgb.bin", "frame_000700_rgb.bin",
                                   "frame_001100_rgb.bin", "frame_001400_rgb.bin", "frame_001600_rgb.bin",
                                   "sweep_all256_nchw"],
                    "elements_per_case": 132300,
                    "bit_diff": 0,
                    "nonfinite": 0,
                    "max_abs_diff": 0.0,
                    "verdict": "PASS",
                },
            },
        ],
        "findings": [
            "偏差在 CNN 之前：preprocess-only 链自身与 trunc_bf16(fp32(k/255)) 不一致，446400/921600 个元素位模式不同。",
            "首个偏差 k=3，仍在 LutBF16 的 min_range/max_range=[-15,15] 之内；k=255（超出该范围）反而精确。输入超出该 range 不能单独解释本次偏差，range 是否参与未证实。",
            "偏差只取决于输入灰阶：每个 k 的 3600 个元素结果一致，124/256 个灰阶偏大，其余 132 个精确。",
            "偏差方向单一：输出等于目标在 bf16 网格上加一个相邻步（f32 位模式差 0x00010000）；5 个灰阶加两步。",
            "MulConst(2^-8) 降低为 tpu.LutBF16(lut_mode=Slope) 后与目标不等价；具体舍入内部机理未证实。",
            "把末端 MulConst 换成显式 1x1 depthwise Conv(weight=2^-8) 后，preprocess-only 与完整 CNN 都逐元素一致，且 lowering 结果不再出现 LutBF16。",
        ],
        "not_archived": [
            "ONNX/npz/cvimodel 等二进制按 build 路径与上表哈希取回，不进入归档",
            "本次不连板，板上 bf16 累加与输出舍入未测",
        ],
        "archive_files": archive_files(args.archive),
    }

    local_out = Path(to_local(args.out))
    local_out.parent.mkdir(parents=True, exist_ok=True)
    local_out.write_text(json.dumps(evidence, ensure_ascii=False, indent=2) + "\n",
                         encoding="utf-8")
    print("wrote", args.out, "archive_files", len(evidence["archive_files"]))


if __name__ == "__main__":
    main()
