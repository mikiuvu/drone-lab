"""@file extract_mlir_excerpts.py
@brief 从三个模型的顶层与 lowering 后 MLIR 抽取归一化链摘录，作为归档文本证据。

每行截断到 360 字符并加省略号，避免 ginfo 地址噪声淹没算子属性；
摘录只保留子图签名、归一化链与紧随其后的首个网络卷积。
"""

import argparse
from pathlib import Path


EXCERPTS = [
    ("prep-only-lut-top", "prep_only_fusedid.mlir", 1, None),
    ("prep-only-lut-final-chain", "prep_only_fusedid_cv181x_bf16_final.mlir", 10, 30),
    ("prep-only-dwconv-top", "prep_only_dwconv.mlir", 1, None),
    ("prep-only-dwconv-final-chain", "prep_only_dwconv_cv181x_bf16_final.mlir", 10, 31),
    ("full-dwconv-top", "infantry_v8n_dwconv_fusedid.mlir", 1, 12),
    ("full-dwconv-final-chain", "infantry_v8n_dwconv_fusedid_cv181x_bf16_final.mlir", 5, 33),
]

MAX_LINE = 360


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    for label, name, first, last in EXCERPTS:
        source = args.build / name
        lines = source.read_text(encoding="utf-8").splitlines()
        selected = lines[first - 1:last]
        body = []
        for index, line in enumerate(selected, start=first):
            text = line if len(line) <= MAX_LINE else line[:MAX_LINE] + "..."
            body.append("%4d: %s" % (index, text))
        target = args.out / (label + ".mlir.txt")
        target.write_text("# 源: %s\n%s\n" % (name, "\n".join(body)), encoding="utf-8")
        print("wrote", target, "lines", len(selected))


if __name__ == "__main__":
    main()
