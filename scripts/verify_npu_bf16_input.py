"""@file verify_npu_bf16_input.py
@brief 主机侧核对 native bf16 输入候选：与基线 cvimodel 在同一输入下逐元素比较输出。
@note 使用 tpu-mlir 自带的 x86 libcviruntime.so（pyruntime_cvi）运行 cvimodel，不需要板卡。
      输入换算、输入写出与基线模型的 f32→bf16 输入 cast 三者在同一帧上闭环：
      基线模型接收 f32，候选模型接收按截断规则生成的 bf16，输出必须逐位相同。
      判定用 float32 位模式（含负零）而非仅数值相等，并记录每帧输入 RGB 的 SHA256。
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import sys

FEATURES = 21
CANDIDATES = 6300
NET_W = 640
NET_H = 480
DEFAULT_TPU_MLIR = Path("/home/devcontainers/tpumlir-venv/lib/python3.10/site-packages/tpu_mlir")


def sha256_of(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def resolve_path(text):
    """接受 Windows 盘符路径（在 WSL 下经 /mnt/<盘符> 访问）与普通路径。"""
    if len(text) > 2 and text[1] == ":" and text[2] in "\\/":
        return Path("/mnt") / text[0].lower() / text[3:].replace("\\", "/")
    return Path(text)


def load_runtime(tpu_mlir_root):
    """导入官方 x86 cvimodel 运行时；动态库搜索路径必须在导入前设置。"""
    library_dir = str(Path(tpu_mlir_root) / "lib")
    os.environ["LD_LIBRARY_PATH"] = library_dir + os.pathsep + os.environ.get("LD_LIBRARY_PATH", "")
    sys.path.insert(0, str(Path(tpu_mlir_root) / "python"))
    import pyruntime_cvi

    return pyruntime_cvi


def bf16_truncate(values):
    """float32 取高 16 位：与基线 cvimodel 输入 cast 实测一致。"""
    bits = values.astype("<f4").view("<u4").astype("<u8")
    return (bits >> 16).astype("<u2")


def bf16_round_to_nearest_even(values):
    """对照规则，仅用于证明截断与四舍五入在本输入域上不等价。"""
    bits = values.astype("<f4").view("<u4").astype("<u8")
    rounded = (bits + 0x7FFF + ((bits >> 16) & 1)) >> 16
    return rounded.astype("<u2")


def rgb_to_f32(rgb_bytes):
    """RGB8 行主序 -> RGB NCHW float 0..1，等价于 writeArmorInputRgbFloat 的同形快速路径。"""
    import numpy as np

    rgb = np.frombuffer(rgb_bytes, dtype=np.uint8).reshape(NET_H, NET_W, 3)
    chw = np.ascontiguousarray(np.transpose(rgb, (2, 0, 1))).astype(np.float32)
    return chw.reshape(1, 3, NET_H, NET_W) / np.float32(255.0)


class CvimodelRunner:
    """官方 x86 运行时上的单模型会话，可跨帧复用。"""

    def __init__(self, runtime, path):
        self.model = runtime.Model(str(path), output_all_tensors=False)
        self.input = self.model.inputs[0]
        self.output = self.model.outputs[0]

    def describe(self):
        return {
            "input_name": self.input.name,
            "input_dtype": self.input.dtype,
            "input_count": int(self.input.size),
            "input_mem_bytes": int(self.input.size) * (2 if self.input.dtype == "bf16" else 4),
            "output_name": self.output.name,
            "output_dtype": self.output.dtype,
            "output_count": int(self.output.size),
        }

    def forward(self, payload):
        import numpy as np

        flat = payload.reshape(-1)
        self.input.data.reshape(-1)[: flat.size] = flat
        self.model.forward()
        return np.array(self.output.data, dtype=np.float32).reshape(FEATURES, CANDIDATES)


def compare(lhs, reference):
    """数值差、float32 位模式、有限性与负零计数；位模式比较才能区分 0.0 与 -0.0。"""
    import numpy as np

    difference = np.abs(lhs.astype(np.float64) - reference.astype(np.float64))
    lhs_bits = lhs.astype("<f4").view("<u4")
    reference_bits = reference.astype("<f4").view("<u4")
    bit_different = int(np.count_nonzero(lhs_bits != reference_bits))
    finite = bool(np.isfinite(lhs).all() and np.isfinite(reference).all())
    return {
        "elements": int(difference.size),
        "bit_equal": int(difference.size) - bit_different,
        "bit_different": bit_different,
        "numeric_exact": int(np.count_nonzero(difference == 0.0)),
        "max_abs_diff": float(difference.max()) if finite else None,
        "mean_abs_diff": float(difference.mean()) if finite else None,
        "lhs_finite": bool(np.isfinite(lhs).all()),
        "rhs_finite": bool(np.isfinite(reference).all()),
        "lhs_negative_zero": int(np.count_nonzero(lhs_bits == 0x80000000)),
        "rhs_negative_zero": int(np.count_nonzero(reference_bits == 0x80000000)),
    }


def sweep_image():
    """480x640x3 合成帧：每行按 0..255 循环，覆盖输入域的每个可能取值。"""
    import numpy as np

    pattern = np.arange(256, dtype=np.uint8)
    row = np.resize(pattern, NET_W)
    plane = np.tile(row, (NET_H, 1))
    image = np.repeat(plane[:, :, None], 3, axis=2)
    if image.shape != (NET_H, NET_W, 3):
        raise SystemExit(f"sweep frame shape {image.shape} != {(NET_H, NET_W, 3)}")
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-model", type=resolve_path, required=True)
    parser.add_argument("--candidate-model", type=resolve_path, required=True)
    parser.add_argument("--validation-dir", type=resolve_path, required=True)
    parser.add_argument("--tpu-mlir-root", type=Path, default=DEFAULT_TPU_MLIR)
    parser.add_argument("--output", type=resolve_path)
    parser.add_argument("--skip-sweep", action="store_true",
                        help="跳过 0..255 全取值合成帧，默认执行")
    parser.add_argument("--negative-control", action="store_true",
                        help="额外用 round-to-nearest-even 作对照，证明截断规则可判别")
    args = parser.parse_args()

    import numpy as np

    runtime = load_runtime(args.tpu_mlir_root)
    baseline = CvimodelRunner(runtime, args.baseline_model)
    candidate = CvimodelRunner(runtime, args.candidate_model)
    baseline_description = baseline.describe()
    candidate_description = candidate.describe()
    if candidate_description["input_dtype"] != "bf16":
        raise SystemExit(
            f"candidate input dtype is {candidate_description['input_dtype']}, expected bf16"
        )
    if baseline_description["input_dtype"] != "f32":
        raise SystemExit(
            f"baseline input dtype is {baseline_description['input_dtype']}, expected f32"
        )
    # 元素数必须一致（同一图像张量），字节数按各自 dtype 校验：f32 为 4 B/元素，bf16 为 2 B/元素。
    expected_count = 3 * NET_H * NET_W
    for description in (baseline_description, candidate_description):
        if description["input_count"] != expected_count:
            raise SystemExit(f"input count {description['input_count']} != {expected_count}")
    if baseline_description["input_mem_bytes"] != expected_count * 4:
        raise SystemExit("baseline input byte size is not 4 B per element")
    if candidate_description["input_mem_bytes"] != expected_count * 2:
        raise SystemExit("candidate input byte size is not 2 B per element")
    if baseline_description["input_count"] != candidate_description["input_count"]:
        raise SystemExit("input element count differs between models")
    if baseline_description["output_count"] != candidate_description["output_count"]:
        raise SystemExit("output element count differs between models")

    lut = bf16_truncate(np.arange(256, dtype=np.float32) / np.float32(255.0))
    evidence = {
        "baseline_model": {"path": str(args.baseline_model),
                           "sha256": sha256_of(args.baseline_model),
                           "tensor": baseline_description},
        "candidate_model": {"path": str(args.candidate_model),
                            "sha256": sha256_of(args.candidate_model),
                            "tensor": candidate_description},
        "input_cast_rule": {
            "rule": "truncate f32 high 16 bits",
            "lut_sha256": hashlib.sha256(lut.tobytes()).hexdigest(),
            "lut_distinct_values": int(len(set(lut.tolist()))),
        },
        "frames": [],
    }

    frames = sorted(args.validation_dir.glob("frame_*_rgb.bin"))
    if not frames:
        raise SystemExit(f"no validation frames in {args.validation_dir}")

    def paired_run(rgb_bytes, frame_label):
        f32 = rgb_to_f32(rgb_bytes)
        baseline_output = baseline.forward(f32)
        candidate_output = candidate.forward(bf16_truncate(f32))
        entry = {
            "frame": frame_label,
            "rgb_sha256": hashlib.sha256(rgb_bytes).hexdigest(),
            "candidate_vs_baseline": compare(candidate_output, baseline_output),
        }
        reference_path = args.validation_dir / f"{frame_label}_ref.npz"
        if reference_path.is_file():
            reference = np.load(reference_path)["output0"].astype(np.float32).reshape(
                FEATURES, CANDIDATES)
            entry["baseline_vs_onnx"] = compare(baseline_output, reference)
        return entry, f32

    for frame in frames:
        label = frame.name.replace("_rgb.bin", "")
        entry, f32 = paired_run(frame.read_bytes(), label)
        if args.negative_control and not evidence.get("negative_control"):
            evidence["negative_control"] = {
                "rule": "round-to-nearest-even",
                "frame": label,
                "candidate_vs_baseline": compare(
                    candidate.forward(bf16_round_to_nearest_even(f32)), baseline.forward(f32)),
            }
        evidence["frames"].append(entry)
        print(f"{label}: {json.dumps(entry['candidate_vs_baseline'], ensure_ascii=False)}",
              flush=True)

    if not args.skip_sweep:
        image = sweep_image()
        entry, _ = paired_run(image.tobytes(), "synthetic_0_255_sweep")
        entry["shape"] = list(image.shape)
        entry["unique_values"] = int(np.unique(image).size)
        evidence["sweep"] = entry
        print(f"sweep: {json.dumps(entry['candidate_vs_baseline'], ensure_ascii=False)}",
              flush=True)

    def bit_exact(entry):
        comparison = entry["candidate_vs_baseline"]
        return (comparison["bit_different"] == 0 and comparison["lhs_finite"]
                and comparison["rhs_finite"])

    checks = list(evidence["frames"]) + ([evidence["sweep"]] if "sweep" in evidence else [])
    mismatched = [entry["frame"] for entry in checks if not bit_exact(entry)]
    evidence["bit_exact_checks"] = len(checks) - len(mismatched)
    evidence["mismatched_frames"] = mismatched

    text = json.dumps(evidence, indent=2, ensure_ascii=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n", encoding="utf-8")
        print(f"written={args.output}")
    if mismatched:
        raise SystemExit(f"bit-exactness failed on: {mismatched}")


if __name__ == "__main__":
    main()
