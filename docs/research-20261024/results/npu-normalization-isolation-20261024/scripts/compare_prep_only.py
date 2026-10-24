"""@file compare_prep_only.py
@brief 比较 preprocess-only 模型输出与 CPU 目标 trunc_bf16(fp32(k/255)) 的逐元素 f32 位模式。

输入为 NCHW 合成帧，平面内按 k = flat_index % 256 覆盖 0..255。每个元素的目标是
把 fp32(k/255) 取高 16 位（trunc_bf16）后按 f32 位模式比较；运行时只加载真正导出的张量
（output_all_tensors=False），forward 后立即深拷贝输出，避免 SharedMem 被覆盖。
报告按 k 汇总 got/expected 与差值，并给出首个偏差 k。
"""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "/home/devcontainers/tpumlir-venv/lib/python3.10/site-packages/tpu_mlir/python")
import pyruntime_cvi as cvi  # noqa: E402


NET_H, NET_W = 480, 640
SHAPE = (1, 3, NET_H, NET_W)
COUNT = NET_H * NET_W * 3


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def describe(model):
    return {
        "inputs": [{"name": t.name, "dtype": t.dtype, "size": int(t.size),
                    "qscale": float(t.qscale), "qzero_point": int(t.qzero_point)}
                   for t in model.inputs],
        "outputs": [{"name": t.name, "dtype": t.dtype, "size": int(t.size),
                     "qscale": float(t.qscale), "qzero_point": int(t.qzero_point)}
                    for t in model.outputs],
    }


def check_contract(desc):
    if len(desc["inputs"]) != 1 or len(desc["outputs"]) != 1:
        raise SystemExit("expected 1 input and 1 output, got %d/%d"
                         % (len(desc["inputs"]), len(desc["outputs"])))
    src, dst = desc["inputs"][0], desc["outputs"][0]
    if src["dtype"] != "u8" or src["size"] != COUNT:
        raise SystemExit("unexpected input: %s" % src)
    if dst["dtype"] != "f32" or dst["size"] != COUNT:
        raise SystemExit("unexpected output: %s" % dst)


def sweep_nchw():
    """NCHW 合成帧：平面内按 flat_index % 256 覆盖输入域的每个取值。"""
    return (np.arange(COUNT, dtype=np.uint32) % 256).astype(np.uint8).reshape(SHAPE)


def cpu_target_bits(k_u8):
    """trunc_bf16(fp32(k/255)) 的 f32 位模式：取 fp32(k/255) 的高 16 位。"""
    f32_bits = (k_u8.astype(np.float32) / np.float32(255.0)).view(np.uint32)
    return f32_bits & np.uint32(0xFFFF0000)


def per_k_summary(k_flat, out_bits):
    rows = []
    for k in range(256):
        mask = k_flat == k
        count = int(np.count_nonzero(mask))
        if count == 0:
            rows.append({"k": k, "count": 0})
            continue
        expected_bits = int(cpu_target_bits(np.array([k], dtype=np.uint8))[0])
        got = out_bits[mask]
        unique, counts = np.unique(got, return_counts=True)
        observed = [{"bits": "0x%08X" % int(b),
                     "f32": float(np.array([b], dtype=np.uint32).view(np.float32)[0]),
                     "count": int(c)}
                    for b, c in zip(unique, counts)]
        matched = int(np.count_nonzero(got == np.uint32(expected_bits)))
        rows.append({
            "k": k, "count": count, "matched": matched, "mismatched": count - matched,
            "expected_bits": "0x%08X" % expected_bits,
            "expected_f32": float(np.array([expected_bits], dtype=np.uint32).view(np.float32)[0]),
            "observed": observed,
        })
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--dump-out", type=Path, default=None,
                        help="保存 forward 后立即拷贝的输出张量（.npy）")
    args = parser.parse_args()

    model = cvi.Model(args.model, output_all_tensors=False)
    desc = describe(model)
    check_contract(desc)
    print("input:", desc["inputs"][0])
    print("output:", desc["outputs"][0])

    k_nchw = sweep_nchw()
    flat_in = np.asarray(model.inputs[0].data).reshape(-1)
    flat_in[:] = k_nchw.reshape(-1)
    model.forward()
    out = np.array(model.outputs[0].data, copy=True)
    if args.dump_out is not None:
        args.dump_out.parent.mkdir(parents=True, exist_ok=True)
        np.save(str(args.dump_out), out)

    k_flat = k_nchw.reshape(-1)
    out_flat = np.asarray(out, dtype=np.float32).reshape(-1)
    if out_flat.size != COUNT:
        raise SystemExit("output element count %d != %d" % (out_flat.size, COUNT))
    out_bits = out_flat.view(np.uint32)
    target_bits = cpu_target_bits(k_flat)
    diff = np.abs(out_flat.astype(np.float64)
                  - target_bits.view(np.float32).astype(np.float64))

    overall = {
        "elements": int(out_flat.size),
        "bit_diff": int(np.count_nonzero(out_bits != target_bits)),
        "numeric_equal": int(np.count_nonzero(diff == 0.0)),
        "max_abs_diff": float(diff.max()) if diff.size else 0.0,
        "nonfinite": int(np.count_nonzero(~np.isfinite(out_flat))
                         + np.count_nonzero(~np.isfinite(target_bits.view(np.float32)))),
        "output_distinct_values": int(np.unique(out_flat).size),
        "target_distinct_values": int(np.unique(target_bits.view(np.float32)).size),
        "output_negative_zero": int(np.count_nonzero(out_bits == 0x80000000)),
    }

    rows = per_k_summary(k_flat, out_bits)
    first_dev = next((row["k"] for row in rows
                      if row.get("mismatched", 0) > 0), None)

    report = {
        "model": args.model,
        "model_sha256": sha256(args.model),
        "tensors": desc,
        "input_layout": "NCHW, k = flat_index % 256",
        "target": "trunc_bf16(fp32(k/255)) widened to f32 (bits = fp32_bits & 0xFFFF0000)",
        "overall": overall,
        "first_deviation_k": first_dev,
        "per_k": rows,
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")

    print("overall:", overall)
    print("first_deviation_k:", first_dev)
    print("k  count  mismatched  expected        observed")
    for row in rows:
        if row.get("mismatched", 0) == 0:
            continue
        observed = ", ".join("%s(x%d)" % (o["bits"], o["count"]) for o in row["observed"])
        print("%3d  %5d  %10d  %s  %s"
              % (row["k"], row["count"], row["mismatched"], row["expected_bits"], observed))
    print("report:", args.report)

    if overall["bit_diff"] or overall["nonfinite"]:
        print("VERDICT: FAIL (bit_diff=%d nonfinite=%d)"
              % (overall["bit_diff"], overall["nonfinite"]))
        raise SystemExit(1)
    print("VERDICT: PASS (all %d elements bit-identical)" % overall["elements"])


if __name__ == "__main__":
    main()
