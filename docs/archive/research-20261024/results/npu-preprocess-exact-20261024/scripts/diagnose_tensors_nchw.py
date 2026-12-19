"""@file diagnose_tensors_nchw.py
@brief 定位 fused-identity 模型与 BF16_quantinput 模型输出的差异来源（只读诊断）。

对同一帧：
  新模型（外部 u8）喂 NCHW 原始字节，forward 后立即快照全部张量；
  旧模型（外部 bf16）喂 trunc_bf16(fp32(k/255))，同样立即快照。
逐张量比较位模式，并把新模型的预处理输出与期望值 trunc_bf16(fp32(k/255)) 对照，
以区分「预处理不等价」与「网络内部累加顺序不同」。
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "/home/devcontainers/tpumlir-venv/lib/python3.10/site-packages/tpu_mlir/python")
import pyruntime_cvi as cvi  # noqa: E402


NET_H, NET_W = 480, 640
SHAPE = (1, 3, NET_H, NET_W)


def snapshot(model):
    return {tensor.name: np.array(tensor.data, copy=True) for tensor in model.outputs}


def bit_view(array):
    if array.dtype == np.float32:
        return array.reshape(-1).view(np.uint32)
    if array.dtype == np.uint16:
        return array.reshape(-1).astype(np.uint32)
    return array.reshape(-1).astype(np.uint32)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new", required=True)
    parser.add_argument("--old", required=True)
    parser.add_argument("--frame", required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    hwc = np.frombuffer(Path(args.frame).read_bytes(), dtype=np.uint8).reshape(NET_H, NET_W, 3)
    k = np.ascontiguousarray(np.transpose(hwc, (2, 0, 1)))
    expected = (np.float32(k.reshape(-1)) / np.float32(255.0)).astype("<f4").view("<u4") >> 16

    new_model = cvi.Model(args.new, output_all_tensors=True)
    old_model = cvi.Model(args.old, output_all_tensors=True)
    np.asarray(new_model.inputs[0].data).reshape(-1)[:] = k.reshape(-1)
    new_model.forward()
    new_out = snapshot(new_model)
    np.asarray(old_model.inputs[0].data).reshape(-1)[:] = expected.astype("<u2").reshape(-1)
    old_model.forward()
    old_out = snapshot(old_model)

    rows = []
    for name in sorted(set(new_out) & set(old_out)):
        a = bit_view(new_out[name])
        b = bit_view(old_out[name])
        if a.size != b.size:
            rows.append({"name": name, "status": "size_mismatch",
                         "new": int(a.size), "old": int(b.size)})
            continue
        rows.append({"name": name, "dtype": str(new_out[name].dtype), "size": int(a.size),
                     "bit_diff": int(np.count_nonzero(a != b))})

    preprocess = []
    for name, value in new_out.items():
        flat = value.reshape(-1)
        if flat.size != expected.size or flat.dtype != np.uint16:
            continue
        bits = flat.astype(np.uint16)
        preprocess.append({"name": name, "matches_trunc_lut": int(np.count_nonzero(bits == expected)),
                           "bit_diff_vs_lut": int(np.count_nonzero(bits != expected))})

    report = {"frame": Path(args.frame).name, "new": args.new, "old": args.old,
              "tensors": rows, "preprocess_candidates": preprocess}
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    for row in rows:
        print("%-52s %s" % (row["name"], row))
    for row in preprocess:
        print("preprocess", row)
    print("report:", args.report)


if __name__ == "__main__":
    main()
