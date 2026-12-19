"""@file compare_outputs_nchw.py
@brief 在 x86 pyruntime_cvi 上按真实 NCHW 布局比较 fused-identity 模型与现 BF16_quantinput 模型。

每个用例：
  新模型（外部 u8，RGB_PLANAR）喂真实 NCHW 字节 k；
  旧模型（外部 bf16）喂 trunc_bf16(fp32(k/255))，即当前 CPU 侧契约。
两个模型共用 SharedMem，因此每次 forward 后立即用 np.array(..., copy=True) 快照输出，
再运行另一个模型。运行时只加载真正导出的张量（output_all_tensors=False），
并对输入/输出名称、dtype、元素数做硬校验，逐位比较 float32 输出。
"""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "/home/devcontainers/tpumlir-venv/lib/python3.10/site-packages/tpu_mlir/python")
import pyruntime_cvi as cvi  # noqa: E402
from tpu_mlir.python.utils.lowering import lowering  # noqa: E402


NET_H, NET_W = 480, 640
SHAPE = (1, 3, NET_H, NET_W)
COUNT = NET_H * NET_W * 3
OUTPUT_NAME = "graph_output_cast_0_Concat_f32"
OUTPUT_COUNT = 21 * 6300


def snapshot(model):
    """forward 之后立即深拷贝输出视图，避免下一次 forward 覆盖同一块 SharedMem。"""
    return {tensor.name: np.array(tensor.data, copy=True) for tensor in model.outputs}


def describe(model):
    return {
        "inputs": [{"name": t.name, "dtype": t.dtype, "size": int(t.size),
                    "qscale": float(t.qscale), "qzero_point": int(t.qzero_point)}
                   for t in model.inputs],
        "outputs": [{"name": t.name, "dtype": t.dtype, "size": int(t.size),
                     "qscale": float(t.qscale), "qzero_point": int(t.qzero_point)}
                    for t in model.outputs],
    }


def check_contract(label, desc, input_dtype, input_name):
    if len(desc["inputs"]) != 1 or len(desc["outputs"]) != 1:
        raise SystemExit("%s: expected 1 input and 1 output, got %d/%d"
                         % (label, len(desc["inputs"]), len(desc["outputs"])))
    src = desc["inputs"][0]
    dst = desc["outputs"][0]
    if src["name"] != input_name or src["dtype"] != input_dtype or src["size"] != COUNT:
        raise SystemExit("%s: unexpected input %s" % (label, src))
    if dst["name"] != OUTPUT_NAME or dst["dtype"] != "f32" or dst["size"] != OUTPUT_COUNT:
        raise SystemExit("%s: unexpected output %s" % (label, dst))


def frame_to_nchw(rgb_bytes):
    """HWC 行主序 RGB8 -> NCHW 连续字节，与 RGB_PLANAR 输入布局一致。"""
    hwc = np.frombuffer(rgb_bytes, dtype=np.uint8).reshape(NET_H, NET_W, 3)
    return np.ascontiguousarray(np.transpose(hwc, (2, 0, 1)))


def sweep_nchw():
    """NCHW 合成帧：每通道平面按 0..255 循环，覆盖输入域的每个取值。"""
    return (np.arange(COUNT, dtype=np.uint32) % 256).astype(np.uint8)


def feed(new_model, old_model, k_nchw):
    flat_new = np.asarray(new_model.inputs[0].data).reshape(-1)
    flat_new[:] = k_nchw.reshape(-1)
    new_model.forward()
    new_out = snapshot(new_model)

    normalized = k_nchw.astype(np.float32) / np.float32(255.0)
    flat_old = np.asarray(old_model.inputs[0].data).reshape(-1)
    flat_old[:] = lowering(normalized, "bf16", SHAPE).reshape(-1)
    old_model.forward()
    old_out = snapshot(old_model)
    return new_out[OUTPUT_NAME], old_out[OUTPUT_NAME]


def compare(lhs, rhs):
    lhs_flat = np.asarray(lhs, dtype=np.float32).reshape(-1)
    rhs_flat = np.asarray(rhs, dtype=np.float32).reshape(-1)
    if lhs_flat.size != rhs_flat.size:
        raise SystemExit("output element count differs: %d vs %d" % (lhs_flat.size, rhs_flat.size))
    lhs_bits = lhs_flat.view(np.uint32)
    rhs_bits = rhs_flat.view(np.uint32)
    difference = np.abs(lhs_flat.astype(np.float64) - rhs_flat.astype(np.float64))
    return {
        "elements": int(lhs_flat.size),
        "bit_diff": int(np.count_nonzero(lhs_bits != rhs_bits)),
        "numeric_equal": int(np.count_nonzero(difference == 0.0)),
        "max_abs_diff": float(difference.max()) if difference.size else 0.0,
        "nonfinite": int(np.count_nonzero(~np.isfinite(lhs_flat))
                         + np.count_nonzero(~np.isfinite(rhs_flat))),
        "new_negative_zero": int(np.count_nonzero(lhs_bits == 0x80000000)),
        "old_negative_zero": int(np.count_nonzero(rhs_bits == 0x80000000)),
        "new_distinct_values": int(np.unique(lhs_flat).size),
        "old_distinct_values": int(np.unique(rhs_flat).size),
    }


def verdict(report):
    """按报告判定是否通过：任一 bit_diff 或 nonfinite 即返回对应用例名。"""
    return [case["input"] for case in report["cases"]
            if case["comparison"]["bit_diff"] or case["comparison"]["nonfinite"]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new", required=True)
    parser.add_argument("--old", required=True)
    parser.add_argument("--frames", nargs="*", default=[])
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    new_model = cvi.Model(args.new, output_all_tensors=False)
    old_model = cvi.Model(args.old, output_all_tensors=False)
    new_desc = describe(new_model)
    old_desc = describe(old_model)
    check_contract("new", new_desc, "u8", "images_raw")
    check_contract("old", old_desc, "bf16", "images")
    if new_desc["outputs"][0] != old_desc["outputs"][0]:
        raise SystemExit("exported output differs: %s vs %s"
                         % (new_desc["outputs"][0], old_desc["outputs"][0]))

    report = {"new": args.new, "old": args.old,
              "new_tensors": new_desc, "old_tensors": old_desc, "cases": []}

    cases = []
    for frame in args.frames:
        payload = Path(frame).read_bytes()
        if len(payload) != COUNT:
            raise SystemExit("%s: expected %d bytes, got %d" % (frame, COUNT, len(payload)))
        cases.append((Path(frame).name, frame_to_nchw(payload), "HWC->NCHW",
                      hashlib.sha256(payload).hexdigest()))
    sweep = sweep_nchw()
    cases.append(("sweep_all256_nchw", sweep, "NCHW",
                  hashlib.sha256(sweep.tobytes()).hexdigest()))

    for label, k_nchw, layout, sha in cases:
        new_out, old_out = feed(new_model, old_model, k_nchw)
        result = compare(new_out, old_out)
        report["cases"].append({"input": label, "layout": layout, "input_sha256": sha,
                                "input_dtype": "u8", "output": OUTPUT_NAME,
                                "comparison": result})
        print("%-24s bit_diff=%-8d nonfinite=%d max_abs_diff=%g"
              % (label, result["bit_diff"], result["nonfinite"], result["max_abs_diff"]))

    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    print("report:", args.report)
    failures = verdict(report)
    if failures:
        print("failed cases (bit_diff or nonfinite):", ", ".join(failures))
        raise SystemExit(1)
    print("all cases bit-identical:", len(report["cases"]))


if __name__ == "__main__":
    main()
