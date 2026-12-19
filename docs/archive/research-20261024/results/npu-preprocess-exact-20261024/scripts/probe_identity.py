"""@file probe_identity.py
@brief 纯 numpy 探针：核对 trunc_bf16(fp32(k/255)) 与精确链 y=(bf16(k)+ReLU(bf16(k)-254))*2^-8。

覆盖 k=0..255 全部取值与位模式，并对照标准 Preprocess 路径（scale=1/255 折叠为 bf16 权重）
的差异数量。链上每一步的中间量在 bf16 中都精确可表示，结果与舍入模式无关。
"""

import json
import sys

import numpy as np

COUNT = 256


def bits_f32(values):
    return np.ascontiguousarray(values, dtype=np.float32).view(np.uint32)


def trunc_bf16(values):
    """取 float32 高 16 位，即现 CPU 侧输入契约使用的截断。"""
    return (bits_f32(values) >> 16).astype(np.uint16)


def rne_bf16(values):
    """float32 -> bf16 的 round-half-to-even，用于模拟 cv18xx bf16 算子舍入。"""
    bits = bits_f32(values).astype(np.uint64)
    return ((bits + 0x7FFF + ((bits >> 16) & 1)) >> 16).astype(np.uint16)


def bf16_to_f32(bits):
    return (bits.astype(np.uint32) << 16).view(np.float32)


def main():
    k = np.arange(COUNT, dtype=np.uint32)
    target = trunc_bf16(k.astype(np.float32) / np.float32(255.0))

    bf16_k = k.astype(np.float32)  # 0..255 在 bf16 中精确
    mask = np.maximum(bf16_k - np.float32(254.0), np.float32(0.0))  # ReLU(k-254)，整数域精确
    chain = rne_bf16((bf16_k + mask) * np.float32(2.0 ** -8))
    scaled = rne_bf16(bf16_k * np.float32(2.0 ** -8))  # bf16(k/256)

    scale_bf16_bits = rne_bf16(np.array([np.float32(1.0) / np.float32(255.0)], dtype=np.float32))
    standard = rne_bf16(bf16_k * bf16_to_f32(scale_bf16_bits))

    identity_mismatch = [int(x) for x in k[scaled != target]]
    report = {
        "domain": "k = 0..255",
        "mask_relu_equals_k_eq_255": bool(np.array_equal(mask, (k == 255).astype(np.float32))),
        "identity_mismatch": identity_mismatch,
        "identity_special_case": [255],
        "chain_mismatch": [int(x) for x in k[chain != target]],
        "standard_preprocess_mismatch_count": int(np.count_nonzero(standard != target)),
        "standard_preprocess_mismatch_head": [int(x) for x in k[standard != target]][:10],
        "bit_patterns": {str(int(kk)): "0x%04X" % int(target[kk]) for kk in (0, 1, 127, 254, 255)},
        "negative_zero_count": int(np.count_nonzero(target == 0x8000)),
        "bf16_scale_1over255": float(bf16_to_f32(scale_bf16_bits)[0]),
        "bf16_scale_1over255_bits": "0x%04X" % int(scale_bf16_bits[0]),
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    exact = not report["chain_mismatch"] and set(identity_mismatch) <= {255}
    print("identity_holds_for_0_254_with_255_special_case:", exact)
    return 0 if exact else 1


if __name__ == "__main__":
    sys.exit(main())
