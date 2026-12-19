"""@file compare_full_cstrategy1_repair2.py
@brief 在 x86 pyruntime_cvi 上比较 repair2 与当前 Cstrategy1。

每个用例：
  从固定 PPM 读取 RGB HWC payload，再 transpose(2,0,1) 成 NCHW；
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


NET_H, NET_W = 480, 640
SHAPE = (1, 3, NET_H, NET_W)
COUNT = NET_H * NET_W * 3
OUTPUT_NAME = "graph_output_cast_0_Concat_f32"
OUTPUT_COUNT = 21 * 6300
OLD_SHA256 = "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a"
NEW_SHA256 = "84d0d318a82782a63bb6d97f9f56f2d825173eaab9ad9469299e5d7ac552efb7"
FIXTURE_ROOT = Path("/mnt/d/Robomaster code/drone/work/npu-aim-fps-20261101/fixture")
FRAME_SPECS = [
    ("frame_000006", "frame_000006.ppm",
     "dba75dfee0e06cac017e0815849728d8c66f73b160462e5c002a4da19aab2ef1",
     "6c919cf4fb478536dbaaca33d647c8e287d27108684df69ae74c6eb4a879fc8e"),
    ("frame_000300", "frame_000300.ppm",
     "3ab82383bef85eb90c7f69b63597d209540fefddb79ff5fc058db7e47e97b463",
     "1c213bfa640b01524a5ab97786ef90b24c32525ca5a470aba742a0ad04951ac1"),
    ("frame_000700", "frame_000700.ppm",
     "74209a6e17ad73f2727fa7df014331b664d0063f548413603cb322b2556d9150",
     "139fa0927bd129fded513602d6559921526f1de4fe03b993502b303eb7e215e5"),
    ("frame_000842", "frame_000842.ppm",
     "142d622fed74d5a9861100c23de42baf4b35735d39dec5667c071d9ee3946f9d",
     "62c47fe710194f8382e7e9252e27ac7c345f48163abe97fe21dec7c7a42e432f"),
    ("frame_001100", "frame_001100.ppm",
     "51a731a287d7d4dd6728b24915c829ce178cc9a2918c78ccc113b405073e2721",
     "27a8f1fa3e7ac569c9263db626cbb4e3b813cca76a8ee6e386c081a1534e5ed9"),
    ("frame_001400", "frame_001400.ppm",
     "9743932d8b73c4f9b6439d16ac93b16bec3b212dfcae670430a9d9558690c860",
     "9175c1c9c2cc5df4f1840a25c4f33e041c9e4e335664cab3d30260bbf2f2b008"),
    ("frame_001600", "frame_001600.ppm",
     "684d92f8206cc6b8d9368ff2804f1451fe283c3221557dbe21bc6ef6860b44bb",
     "a867ec86a1fe8b952c7f80237edd2518a353290244969dad47f7dc876f63162b"),
]


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def skip_ppm_space(data, offset):
    if offset >= len(data):
        raise RuntimeError("PPM header ended unexpectedly")
    if data[offset:offset + 1] == b"#":
        newline = data.find(b"\n", offset)
        if newline < 0:
            raise RuntimeError("unterminated PPM comment")
        return skip_ppm_space(data, newline + 1)
    if data[offset:offset + 1].isspace():
        return skip_ppm_space(data, offset + 1)
    return offset


def read_ppm_token(data, offset):
    start = skip_ppm_space(data, offset)
    end = start
    while (end < len(data) and not data[end:end + 1].isspace()
           and data[end:end + 1] != b"#"):
        end += 1
    if end == start:
        raise RuntimeError("empty PPM header token")
    return data[start:end], end


def parse_p6(path, width, height):
    data = Path(path).read_bytes()
    magic, offset = read_ppm_token(data, 0)
    width_token, offset = read_ppm_token(data, offset)
    height_token, offset = read_ppm_token(data, offset)
    maxval_token, offset = read_ppm_token(data, offset)
    if magic != b"P6":
        raise RuntimeError(f"unsupported PPM magic in {path}: {magic!r}")
    if int(width_token) != width or int(height_token) != height:
        raise RuntimeError(f"unexpected PPM dimensions in {path}")
    if int(maxval_token) != 255:
        raise RuntimeError(f"unsupported PPM maxval in {path}: {maxval_token!r}")
    if offset >= len(data) or not data[offset:offset + 1].isspace():
        raise RuntimeError(f"missing PPM raster separator in {path}")
    payload = data[offset + 1:]
    if len(payload) != COUNT:
        raise RuntimeError(f"PPM raster size {len(payload)} != {COUNT} in {path}")
    return payload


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
    if src["qscale"] != 1.0 or src["qzero_point"] != 0:
        raise SystemExit("%s: unexpected input quantization %s" % (label, src))
    if dst["name"] != OUTPUT_NAME or dst["dtype"] != "f32" or dst["size"] != OUTPUT_COUNT:
        raise SystemExit("%s: unexpected output %s" % (label, dst))


def frame_to_nchw(rgb_bytes):
    """HWC 行主序 RGB8 -> NCHW 连续字节，与 RGB_PLANAR 输入布局一致。"""
    hwc = np.frombuffer(rgb_bytes, dtype=np.uint8).reshape(NET_H, NET_W, 3)
    return np.ascontiguousarray(np.transpose(hwc, (2, 0, 1)))


def sweep_hwc():
    """RGB 异值 HWC 合成帧，三通道均覆盖 0..255。"""
    row = np.arange(NET_W, dtype=np.uint32) % 256
    red = np.tile(row, (NET_H, 1))
    green = 255 - red
    blue = (197 * red) % 256
    return np.stack((red, green, blue), axis=2).astype(np.uint8)


def trunc_bf16_bits(normalized):
    f32_bits = np.asarray(normalized, dtype=np.float32).view(np.uint32)
    return (f32_bits & np.uint32(0xFFFF0000)).astype(np.uint32)


def feed(new_model, old_model, k_nchw):
    flat_new = np.asarray(new_model.inputs[0].data).reshape(-1)
    flat_new[:] = k_nchw.reshape(-1)
    new_model.forward()
    new_out = snapshot(new_model)

    normalized = k_nchw.astype(np.float32) / np.float32(255.0)
    flat_old = np.asarray(old_model.inputs[0].data).reshape(-1)
    old_bits = trunc_bf16_bits(normalized)
    flat_old[:] = (old_bits >> 16).astype(np.uint16).reshape(-1)
    old_model.forward()
    old_out = snapshot(old_model)
    return new_out[OUTPUT_NAME], old_out[OUTPUT_NAME], normalized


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
            if case["comparison"]["bit_diff"] or case["comparison"]["nonfinite"]
            or case["baseline_input_bit_diff"]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new", required=True)
    parser.add_argument("--old", required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    new_model = cvi.Model(args.new, output_all_tensors=False)
    old_model = cvi.Model(args.old, output_all_tensors=False)
    new_sha256 = sha256(Path(args.new))
    old_sha256 = sha256(Path(args.old))
    if new_sha256 != NEW_SHA256:
        raise SystemExit("new model SHA-256 mismatch: %s" % new_sha256)
    if old_sha256 != OLD_SHA256:
        raise SystemExit("old model SHA-256 mismatch: %s" % old_sha256)
    new_desc = describe(new_model)
    old_desc = describe(old_model)
    check_contract("new", new_desc, "u8", "images_raw")
    check_contract("old", old_desc, "bf16", "images")
    if new_desc["outputs"][0] != old_desc["outputs"][0]:
        raise SystemExit("exported output differs: %s vs %s"
                         % (new_desc["outputs"][0], old_desc["outputs"][0]))

    report = {"new": args.new, "old": args.old,
              "new_sha256": new_sha256, "old_sha256": old_sha256,
              "new_tensors": new_desc, "old_tensors": old_desc, "cases": []}

    cases = []
    fixture_records = []
    for label, filename, expected_ppm_sha, expected_hwc_sha in FRAME_SPECS:
        ppm_path = FIXTURE_ROOT / filename
        ppm_sha = sha256(ppm_path)
        if ppm_sha != expected_ppm_sha:
            raise SystemExit(f"{filename}: PPM SHA-256 mismatch: {ppm_sha}")
        source_hwc = parse_p6(ppm_path, NET_W, NET_H)
        source_hwc_sha = hashlib.sha256(source_hwc).hexdigest()
        if source_hwc_sha != expected_hwc_sha:
            raise SystemExit(f"{filename}: HWC SHA-256 mismatch: {source_hwc_sha}")
        derived_nchw = frame_to_nchw(source_hwc)
        derived_nchw_sha = hashlib.sha256(derived_nchw.tobytes()).hexdigest()
        if derived_nchw.shape != (3, NET_H, NET_W):
            raise SystemExit(f"{filename}: NCHW shape mismatch: {derived_nchw.shape}")
        cases.append((label, derived_nchw))
        fixture_records.append({
            "frame": label,
            "ppm_path": str(ppm_path),
            "source_ppm_sha256": ppm_sha,
            "source_HWC_sha256": source_hwc_sha,
            "derived_NCHW_sha256": derived_nchw_sha,
            "source_HWC_shape": [NET_H, NET_W, 3],
            "derived_NCHW_shape": [3, NET_H, NET_W],
            "layout_transform": "reshape(480,640,3).transpose(2,0,1)",
        })
    sweep_hwc_array = sweep_hwc()
    sweep_nchw_array = np.ascontiguousarray(np.transpose(sweep_hwc_array, (2, 0, 1)))
    cases.append(("sweep_all256_rgb", sweep_nchw_array))
    fixture_records.append({
        "frame": "sweep_all256_rgb",
        "ppm_path": None,
        "source_ppm_sha256": None,
        "source_HWC_sha256": hashlib.sha256(sweep_hwc_array.tobytes()).hexdigest(),
        "derived_NCHW_sha256": hashlib.sha256(sweep_nchw_array.tobytes()).hexdigest(),
        "source_HWC_shape": [NET_H, NET_W, 3],
        "derived_NCHW_shape": [3, NET_H, NET_W],
        "pattern": "R=x%256, G=255-R, B=(197*R)%256",
        "layout_transform": "reshape(480,640,3).transpose(2,0,1)",
    })
    fixture_record = {item["frame"]: item for item in fixture_records}

    for label, k_nchw in cases:
        new_out, old_out, normalized = feed(new_model, old_model, k_nchw)
        result = compare(new_out, old_out)
        expected_old_input = trunc_bf16_bits(normalized)
        actual_old_input = np.asarray(old_model.inputs[0].data, dtype=np.uint16)
        old_input_bits = (actual_old_input.astype(np.uint32) << 16)
        old_input_diff = int(np.count_nonzero(old_input_bits.reshape(-1) != expected_old_input.reshape(-1)))
        report["cases"].append({"input": label,
                                "input_dtype": "u8",
                                "output": OUTPUT_NAME,
                                **fixture_record[label],
                                "baseline_input_sha256": hashlib.sha256(normalized.tobytes()).hexdigest(),
                                "baseline_input_high16_sha256": hashlib.sha256(expected_old_input.tobytes()).hexdigest(),
                                "baseline_input_bit_diff": old_input_diff,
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
