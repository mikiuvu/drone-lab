"""@file analyze_prep_only.py
@brief 汇总 preprocess-only 报告的逐 k 偏差：统计 float32 位模式差与出现区间。

输入是 compare_prep_only.py 生成的报告；输出每个 k 的 expected/got 位模式、差值，
以及首个偏差 k 与偏差 k 的分布，用于判断偏差是否与 LutBF16 的 min/max_range 相关。

差值单位说明：报告里的差值直接在 float32 位模式上计算。bf16 是 float32 的高 16 位，
所以 f32 位模式加 0x00010000（65536）等于 bf16 位模式加 1，即一个相邻可表示值；
0x00020000（131072）等于两个相邻步。这里的 65536/131072 是 f32 位模式距离，
不是 65536 倍 bf16 ULP。
"""

import argparse
import json
from collections import Counter
from pathlib import Path


BF16_STEP_IN_F32_BITS = 0x00010000


def f32_bit_delta(expected_hex, got_hex):
    """两个 f32 位模式之差；两侧都在 bf16 网格上时，除以 0x10000 即相邻步数。"""
    return int(got_hex, 16) - int(expected_hex, 16)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    report = json.loads(args.report.read_text(encoding="utf-8"))
    rows = [row for row in report["per_k"] if row.get("count", 0) > 0]
    mismatched = [row for row in rows if row["mismatched"] > 0]
    exact = [row for row in rows if row["mismatched"] == 0]

    deltas = Counter()
    for row in mismatched:
        got = row["observed"][0]["bits"]
        deltas[f32_bit_delta(row["expected_bits"], got)] += 1

    print("mismatched_k:", len(mismatched), "exact_k:", len(exact))
    print("first_deviation_k:", report["first_deviation_k"])
    print("f32_bit_delta_histogram:", dict(sorted(deltas.items())))
    print("bf16_step_histogram:",
          {str(d // BF16_STEP_IN_F32_BITS): c for d, c in sorted(deltas.items())})
    print("mismatched k:", ",".join(str(row["k"]) for row in mismatched))
    print("exact k:", ",".join(str(row["k"]) for row in exact))
    print("k  expected_bits  got_bits  f32_bit_delta  bf16_steps")
    for row in mismatched:
        got = row["observed"][0]
        delta = f32_bit_delta(row["expected_bits"], got["bits"])
        print("%3d  %s  %s  %+d  %+d"
              % (row["k"], row["expected_bits"], got["bits"],
                 delta, delta // BF16_STEP_IN_F32_BITS))

    print("k  expected_bits  got_bits  f32_bit_delta  bf16_steps  (exact)")
    for row in exact:
        delta = f32_bit_delta(row["expected_bits"], row["observed"][0]["bits"])
        print("%3d  %s  %s  %+d  %+d"
              % (row["k"], row["expected_bits"], row["observed"][0]["bits"],
                 delta, delta // BF16_STEP_IN_F32_BITS))

    summary = {
        "mismatched_k": len(mismatched),
        "exact_k": len(exact),
        "first_deviation_k": report["first_deviation_k"],
        "f32_bit_delta_histogram": {str(k): v for k, v in sorted(deltas.items())},
        "bf16_step_histogram": {str(k // BF16_STEP_IN_F32_BITS): v
                                for k, v in sorted(deltas.items())},
        "delta_unit": "f32 bit pattern; 0x00010000 == 1 adjacent bf16 step",
        "mismatched_k_list": [row["k"] for row in mismatched],
    }
    out = args.report.with_name("prep-only-analysis.json")
    out.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("analysis:", out)


if __name__ == "__main__":
    main()
