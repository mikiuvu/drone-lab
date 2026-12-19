"""@file extract_mlir_excerpts.py
@brief 从各变体的 MLIR 中摘录模块头、主函数签名与预处理算子链，供归档核对。

长行（tpu.Group 的切片属性）截断到 240 字符；只保留定位算子链所需的信息。
"""

from pathlib import Path

BUILD = Path(r"D:\Robomaster code\drone\build\npu-preprocess-exact-20261024")
OUT = Path(r"D:\Robomaster code\drone\docs\research-20261024\results\npu-preprocess-exact-20261024\mlir")
LIMIT = 240

VARIANTS = {
    "equal255": {
        "top": BUILD / "infantry_v8n_uint8in.mlir",
        "final": None,
        "note": "model_deploy 退出 1（CompareConst.cpp:32 UNREACHABLE），未生成 lowering 后 MLIR",
    },
    "relu-default": {
        "top": BUILD / "relu" / "infantry_v8n_uint8in_relu.mlir",
        "final": BUILD / "relu" / "infantry_v8n_cv181x_BF16_uint8in_relu" / "final.mlir",
        "note": "外部输入保持 f32",
    },
    "relu-quantinput": {
        "top": BUILD / "relu" / "infantry_v8n_uint8in_relu.mlir",
        "final": BUILD / "relu" / "infantry_v8n_cv181x_BF16_uint8in_relu_quantinput" / "final.mlir",
        "note": "--quant_input：外部输入为 bf16",
    },
    "relu-fused-identity": {
        "top": BUILD / "relu" / "fused-identity" / "infantry_v8n_relu_fusedid.mlir",
        "final": BUILD / "relu" / "fused-identity" / "infantry_v8n_cv181x_BF16_relu_fusedid" / "final.mlir",
        "note": "--fuse_preprocess --customization_format RGB_PLANAR：外部输入为 ui8",
    },
}

CHAIN_OPS = ("top.Cast", "top.CompareConst", "top.Sub", "top.Relu", "top.Add",
             "top.Mul", "top.MulConst", "top.AddConst", "top.Input")


def clip(text):
    text = text.rstrip()
    return text if len(text) <= LIMIT else text[:LIMIT] + " ...<truncated>"


def module_header(path):
    lines = path.read_text(encoding="utf-8").splitlines()
    out = []
    for line in lines[:6]:
        out.append(clip(line))
    return out


def main_signature(path):
    for line in path.read_text(encoding="utf-8").splitlines():
        if "func.func @main(" in line:
            return clip(line)
    return "<func.func @main not found>"


def chain_lines(path, count=10):
    """从 func.func @main 之后连续收集预处理链算子，遇到首个网络算子即停止。"""
    out = []
    started = False
    for line in path.read_text(encoding="utf-8").splitlines():
        if "func.func @main(" in line:
            started = True
            continue
        if not started:
            continue
        if "top.None" in line:
            continue
        if any(op in line for op in CHAIN_OPS):
            out.append(clip(line))
            if len(out) >= count:
                break
            continue
        if line.strip():
            break
    return out


def first_ops(path, count=14):
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith(("%", "\"tpu.")) and not stripped.startswith("%0 = \"top.Input\""):
            out.append(clip(line))
            if len(out) >= count:
                break
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for name, files in VARIANTS.items():
        sections = []
        top = files["top"]
        if top and top.is_file():
            sections.append("# 顶层 MLIR: %s" % top)
            sections.extend(module_header(top))
            sections.append("")
            sections.append("# 主函数签名")
            sections.append(main_signature(top))
            sections.append("")
            sections.append("# 预处理算子链（首个网络卷积之前）")
            sections.extend(chain_lines(top))
        final = files["final"]
        note = files.get("note")
        if note:
            sections.append("")
            sections.append("# 说明: %s" % note)
        if final and final.is_file():
            sections.append("")
            sections.append("# lowering 后 MLIR: %s" % final)
            sections.extend(module_header(final))
            sections.append("")
            sections.append("# 主函数签名")
            sections.append(main_signature(final))
            sections.append("")
            sections.append("# 前若干个 tpu 算子")
            sections.extend(first_ops(final))
        target = OUT / ("%s.mlir.txt" % name)
        target.write_text("\n".join(sections) + "\n", encoding="utf-8")
        print("wrote", target)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
