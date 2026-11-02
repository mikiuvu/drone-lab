"""Compare a BF16-output preprocessing model followed by the unchanged C model."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "/home/devcontainers/tpumlir-venv/lib/python3.10/site-packages/tpu_mlir/python")
import pyruntime_cvi as cvi  # noqa: E402


NET_H = 480
NET_W = 640
IMAGE_COUNT = 3 * NET_H * NET_W
C_OUTPUT_COUNT = 21 * 6300
PREFIX_OUTPUT_NAME = "scaled_input_Conv_f32_bf16"
C_OUTPUT_NAME = "graph_output_cast_0_Concat_f32"
PREFIX_SHA256 = "eb418231dec3e84b0edda2e7f68e1926ff9b12d0c7b5862f9fcd21360745977e"
C_SHA256 = "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a"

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


def sha256_bytes(payload):
    return hashlib.sha256(payload).hexdigest()


def sha256_path(path):
    return sha256_bytes(Path(path).read_bytes())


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


def parse_p6(path):
    data = Path(path).read_bytes()
    magic, offset = read_ppm_token(data, 0)
    width_token, offset = read_ppm_token(data, offset)
    height_token, offset = read_ppm_token(data, offset)
    maxval_token, offset = read_ppm_token(data, offset)
    if magic != b"P6" or int(width_token) != NET_W or int(height_token) != NET_H:
        raise RuntimeError(f"unexpected PPM header in {path}")
    if int(maxval_token) != 255:
        raise RuntimeError(f"unsupported PPM maxval in {path}: {maxval_token!r}")
    if offset >= len(data) or not data[offset:offset + 1].isspace():
        raise RuntimeError(f"missing PPM raster separator in {path}")
    payload = data[offset + 1:]
    if len(payload) != IMAGE_COUNT:
        raise RuntimeError(f"PPM raster size {len(payload)} != {IMAGE_COUNT} in {path}")
    return payload


def hwc_to_nchw(rgb_bytes):
    hwc = np.frombuffer(rgb_bytes, dtype=np.uint8).reshape(NET_H, NET_W, 3)
    return np.ascontiguousarray(np.transpose(hwc, (2, 0, 1)))


def sweep_hwc():
    row = np.arange(NET_W, dtype=np.uint32) % 256
    red = np.tile(row, (NET_H, 1))
    green = 255 - red
    blue = (197 * red) % 256
    return np.stack((red, green, blue), axis=2).astype(np.uint8)


def cpu_truncated_bf16(nchw):
    normalized = np.asarray(nchw, dtype=np.float32) / np.float32(255.0)
    fp32_bits = normalized.view(np.uint32)
    return ((fp32_bits & np.uint32(0xFFFF0000)) >> 16).astype(np.uint16)


def bf16_to_float32(bits):
    fp32_bits = bits.astype(np.uint32) << 16
    return fp32_bits.view(np.float32)


def snapshot(model):
    return {tensor.name: np.array(tensor.data, copy=True) for tensor in model.outputs}


def describe(model):
    return {
        "inputs": [
            {
                "name": tensor.name,
                "dtype": tensor.dtype,
                "size": int(tensor.size),
                "qscale": float(tensor.qscale),
                "qzero_point": int(tensor.qzero_point),
                "array_dtype": str(np.asarray(tensor.data).dtype),
                "itemsize": int(np.asarray(tensor.data).dtype.itemsize),
                "mem_bytes": int(np.asarray(tensor.data).nbytes),
            }
            for tensor in model.inputs
        ],
        "outputs": [
            {
                "name": tensor.name,
                "dtype": tensor.dtype,
                "size": int(tensor.size),
                "qscale": float(tensor.qscale),
                "qzero_point": int(tensor.qzero_point),
                "array_dtype": str(np.asarray(tensor.data).dtype),
                "itemsize": int(np.asarray(tensor.data).dtype.itemsize),
                "mem_bytes": int(np.asarray(tensor.data).nbytes),
            }
            for tensor in model.outputs
        ],
    }


def check_contracts(prefix_desc, c_desc):
    if len(prefix_desc["inputs"]) != 1 or len(prefix_desc["outputs"]) != 1:
        raise SystemExit("prefix must expose exactly one input and one output")
    src = prefix_desc["inputs"][0]
    dst = prefix_desc["outputs"][0]
    expected_src = {
        "name": "images_raw",
        "dtype": "u8",
        "size": IMAGE_COUNT,
        "qscale": 1.0,
        "qzero_point": 0,
        "array_dtype": "uint8",
        "itemsize": 1,
        "mem_bytes": IMAGE_COUNT,
    }
    expected_dst = {
        "name": PREFIX_OUTPUT_NAME,
        "dtype": "bf16",
        "size": IMAGE_COUNT,
        "qscale": 1.0,
        "qzero_point": 0,
        "array_dtype": "uint16",
        "itemsize": 2,
        "mem_bytes": IMAGE_COUNT * 2,
    }
    if src != expected_src:
        raise SystemExit(f"prefix input contract mismatch: {src}")
    if dst != expected_dst:
        raise SystemExit(f"prefix output contract mismatch: {dst}")

    if len(c_desc["inputs"]) != 1 or len(c_desc["outputs"]) != 1:
        raise SystemExit("C model must expose exactly one input and one output")
    c_src = c_desc["inputs"][0]
    c_dst = c_desc["outputs"][0]
    if (c_src["name"] != "images" or c_src["dtype"] != "bf16"
            or c_src["size"] != IMAGE_COUNT or c_src["qscale"] != 1.0
            or c_src["qzero_point"] != 0 or c_src["array_dtype"] != "uint16"
            or c_src["itemsize"] != 2 or c_src["mem_bytes"] != IMAGE_COUNT * 2):
        raise SystemExit(f"C input contract mismatch: {c_src}")
    if (c_dst["name"] != C_OUTPUT_NAME or c_dst["dtype"] != "f32"
            or c_dst["size"] != C_OUTPUT_COUNT or c_dst["qscale"] != 1.0
            or c_dst["qzero_point"] != 0 or c_dst["array_dtype"] != "float32"
            or c_dst["itemsize"] != 4 or c_dst["mem_bytes"] != C_OUTPUT_COUNT * 4):
        raise SystemExit(f"C output contract mismatch: {c_dst}")


def compare_float_outputs(lhs, rhs):
    lhs_flat = np.asarray(lhs, dtype=np.float32).reshape(-1)
    rhs_flat = np.asarray(rhs, dtype=np.float32).reshape(-1)
    if lhs_flat.size != rhs_flat.size:
        raise RuntimeError(f"output size differs: {lhs_flat.size} vs {rhs_flat.size}")
    lhs_bits = lhs_flat.view(np.uint32)
    rhs_bits = rhs_flat.view(np.uint32)
    difference = np.abs(lhs_flat.astype(np.float64) - rhs_flat.astype(np.float64))
    return {
        "elements": int(lhs_flat.size),
        "bit_diff": int(np.count_nonzero(lhs_bits != rhs_bits)),
        "numeric_equal": int(np.count_nonzero(difference == 0.0)),
        "max_abs_diff": float(difference.max()) if difference.size else 0.0,
        "nonfinite_a": int(np.count_nonzero(~np.isfinite(lhs_flat))),
        "nonfinite_b": int(np.count_nonzero(~np.isfinite(rhs_flat))),
        "a_sha256": sha256_bytes(lhs_bits.astype("<u4").tobytes()),
        "b_sha256": sha256_bytes(rhs_bits.astype("<u4").tobytes()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", required=True)
    parser.add_argument("--c-model", required=True)
    parser.add_argument("--fixture-root", required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    prefix_sha = sha256_path(args.prefix)
    c_sha = sha256_path(args.c_model)
    if prefix_sha != PREFIX_SHA256:
        raise SystemExit(f"prefix model SHA-256 mismatch: {prefix_sha}")
    if c_sha != C_SHA256:
        raise SystemExit(f"C model SHA-256 mismatch: {c_sha}")

    prefix_model = cvi.Model(args.prefix, output_all_tensors=False)
    c_baseline = cvi.Model(args.c_model, output_all_tensors=False)
    c_chained = cvi.Model(args.c_model, output_all_tensors=False)
    prefix_desc = describe(prefix_model)
    c_baseline_desc = describe(c_baseline)
    c_chained_desc = describe(c_chained)
    check_contracts(prefix_desc, c_baseline_desc)
    if c_baseline_desc != c_chained_desc:
        raise SystemExit("independent C model instances expose different contracts")

    cases = []
    fixture_root = Path(args.fixture_root)
    for label, filename, expected_ppm_sha, expected_hwc_sha in FRAME_SPECS:
        ppm_path = fixture_root / filename
        ppm_sha = sha256_path(ppm_path)
        source_hwc = parse_p6(ppm_path)
        source_hwc_sha = sha256_bytes(source_hwc)
        if ppm_sha != expected_ppm_sha:
            raise SystemExit(f"{filename}: PPM SHA-256 mismatch: {ppm_sha}")
        if source_hwc_sha != expected_hwc_sha:
            raise SystemExit(f"{filename}: HWC SHA-256 mismatch: {source_hwc_sha}")
        nchw = hwc_to_nchw(source_hwc)
        cases.append({
            "frame": label,
            "ppm_path": str(ppm_path),
            "source_ppm_sha256": ppm_sha,
            "source_HWC_sha256": source_hwc_sha,
            "derived_NCHW_sha256": sha256_bytes(nchw.tobytes()),
            "source_HWC_shape": [NET_H, NET_W, 3],
            "derived_NCHW_shape": [3, NET_H, NET_W],
            "layout_transform": "reshape(480,640,3).transpose(2,0,1)",
            "nchw": nchw,
        })

    sweep = sweep_hwc()
    sweep_nchw = np.ascontiguousarray(np.transpose(sweep, (2, 0, 1)))
    cases.append({
        "frame": "sweep_all256_rgb",
        "ppm_path": None,
        "source_ppm_sha256": None,
        "source_HWC_sha256": sha256_bytes(sweep.tobytes()),
        "derived_NCHW_sha256": sha256_bytes(sweep_nchw.tobytes()),
        "source_HWC_shape": [NET_H, NET_W, 3],
        "derived_NCHW_shape": [3, NET_H, NET_W],
        "layout_transform": "reshape(480,640,3).transpose(2,0,1)",
        "pattern": "R=x%256, G=255-R, B=(197*R)%256",
        "nchw": sweep_nchw,
    })

    case_results = []
    for case in cases:
        nchw = case.pop("nchw")
        expected_bf16 = cpu_truncated_bf16(nchw)

        prefix_input = np.asarray(prefix_model.inputs[0].data).reshape(-1)
        prefix_input[:] = nchw.reshape(-1)
        prefix_model.forward()
        prefix_out = snapshot(prefix_model)[PREFIX_OUTPUT_NAME]
        prefix_bits = np.asarray(prefix_out, dtype=np.uint16).reshape(-1)
        prefix_out_f32 = bf16_to_float32(prefix_bits)
        prefix_diff = int(np.count_nonzero(prefix_bits != expected_bf16.reshape(-1)))
        prefix_nonfinite = int(np.count_nonzero(~np.isfinite(prefix_out_f32)))

        baseline_input = np.asarray(c_baseline.inputs[0].data).reshape(-1)
        baseline_input[:] = expected_bf16.reshape(-1)
        c_baseline.forward()
        baseline_out = snapshot(c_baseline)[C_OUTPUT_NAME]

        chained_input = np.asarray(c_chained.inputs[0].data).reshape(-1)
        chained_input[:] = prefix_bits
        handoff_diff = int(np.count_nonzero(chained_input != prefix_bits))
        c_chained.forward()
        chained_out = snapshot(c_chained)[C_OUTPUT_NAME]
        c_comparison = compare_float_outputs(baseline_out, chained_out)

        case_results.append({
            **case,
            "prefix": {
                "elements": IMAGE_COUNT,
                "expected_bf16_sha256": sha256_bytes(expected_bf16.reshape(-1).astype("<u2").tobytes()),
                "observed_bf16_sha256": sha256_bytes(prefix_bits.astype("<u2").tobytes()),
                "bit_diff": prefix_diff,
                "nonfinite": prefix_nonfinite,
                "distinct_values": int(np.unique(prefix_bits).size),
            },
            "handoff": {
                "elements": IMAGE_COUNT,
                "bit_diff": handoff_diff,
                "c_input_sha256": sha256_bytes(chained_input.astype("<u2").tobytes()),
            },
            "c_comparison": c_comparison,
        })
        print(
            f"{case['frame']:<24} prefix_diff={prefix_diff:<3d} "
            f"handoff_diff={handoff_diff:<3d} c_diff={c_comparison['bit_diff']:<3d} "
            f"nonfinite={c_comparison['nonfinite_a'] + c_comparison['nonfinite_b']}"
        )

    failures = [
        case["frame"]
        for case in case_results
        if case["prefix"]["bit_diff"]
        or case["prefix"]["nonfinite"]
        or case["handoff"]["bit_diff"]
        or case["c_comparison"]["bit_diff"]
        or case["c_comparison"]["nonfinite_a"]
        or case["c_comparison"]["nonfinite_b"]
    ]
    report = {
        "schema": "two-model-preprocess-offline/v1",
        "prefix_model": args.prefix,
        "prefix_sha256": prefix_sha,
        "c_model": args.c_model,
        "c_sha256": c_sha,
        "prefix_tensors": prefix_desc,
        "c_tensors": c_baseline_desc,
        "cases": case_results,
        "summary": {
            "cases": len(case_results),
            "prefix_elements_per_case": IMAGE_COUNT,
            "c_elements_per_case": C_OUTPUT_COUNT,
            "prefix_bit_diff_total": sum(case["prefix"]["bit_diff"] for case in case_results),
            "handoff_bit_diff_total": sum(case["handoff"]["bit_diff"] for case in case_results),
            "c_bit_diff_total": sum(case["c_comparison"]["bit_diff"] for case in case_results),
            "nonfinite_total": sum(
                case["prefix"]["nonfinite"]
                + case["c_comparison"]["nonfinite_a"]
                + case["c_comparison"]["nonfinite_b"]
                for case in case_results
            ),
            "failed_cases": failures,
            "verdict": "PASS" if not failures else "FAIL",
        },
    }
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("report:", args.report)
    if failures:
        print("failed cases:", ", ".join(failures))
        raise SystemExit(1)
    print("all cases pass")


if __name__ == "__main__":
    main()
