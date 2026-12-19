"""Compare the unchanged C model FP32 output with the BF16-output variant."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, "/home/devcontainers/tpumlir-venv/lib/python3.10/site-packages/tpu_mlir/python")
import pyruntime_cvi as cvi  # noqa: E402


NET_H = 480
NET_W = 640
IMAGE_COUNT = 3 * NET_H * NET_W
OUTPUT_COUNT = 21 * 6300
BASELINE_OUTPUT = "graph_output_cast_0_Concat_f32"
CANDIDATE_OUTPUT = "graph_output_cast_0_Concat"

FRAME_SPECS = [
    ("frame_000006",
     "dba75dfee0e06cac017e0815849728d8c66f73b160462e5c002a4da19aab2ef1",
     "6c919cf4fb478536dbaaca33d647c8e287d27108684df69ae74c6eb4a879fc8e"),
    ("frame_000300",
     "3ab82383bef85eb90c7f69b63597d209540fefddb79ff5fc058db7e47e97b463",
     "1c213bfa640b01524a5ab97786ef90b24c32525ca5a470aba742a0ad04951ac1"),
    ("frame_000700",
     "74209a6e17ad73f2727fa7df014331b664d0063f548413603cb322b2556d9150",
     "139fa0927bd129fded513602d6559921526f1de4fe03b993502b303eb7e215e5"),
    ("frame_000842",
     "142d622fed74d5a9861100c23de42baf4b35735d39dec5667c071d9ee3946f9d",
     "62c47fe710194f8382e7e9252e27ac7c345f48163abe97fe21dec7c7a42e432f"),
    ("frame_001100",
     "51a731a287d7d4dd6728b24915c829ce178cc9a2918c78ccc113b405073e2721",
     "27a8f1fa3e7ac569c9263db626cbb4e3b813cca76a8ee6e386c081a1534e5ed9"),
    ("frame_001400",
     "9743932d8b73c4f9b6439d16ac93b16bec3b212dfcae670430a9d9558690c860",
     "9175c1c9c2cc5df4f1840a25c4f33e041c9e4e335664cab3d30260bbf2f2b008"),
    ("frame_001600",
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
        raise RuntimeError(f"unsupported PPM maxval in {path}")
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


def check_input(desc, label):
    if len(desc["inputs"]) != 1 or len(desc["outputs"]) != 1:
        raise SystemExit(f"{label}: expected one input and one output")
    src = desc["inputs"][0]
    expected = {
        "name": "images",
        "dtype": "bf16",
        "size": IMAGE_COUNT,
        "qscale": 1.0,
        "qzero_point": 0,
        "array_dtype": "uint16",
        "itemsize": 2,
        "mem_bytes": IMAGE_COUNT * 2,
    }
    if src != expected:
        raise SystemExit(f"{label}: input contract mismatch: {src}")


def check_outputs(baseline_desc, candidate_desc):
    baseline = baseline_desc["outputs"][0]
    candidate = candidate_desc["outputs"][0]
    expected_common = {
        "size": OUTPUT_COUNT,
        "qscale": 1.0,
        "qzero_point": 0,
    }
    for label, out in (("baseline", baseline), ("candidate", candidate)):
        for key, value in expected_common.items():
            if out[key] != value:
                raise SystemExit(f"{label}: output {key} mismatch: {out}")
    if (baseline["name"] != BASELINE_OUTPUT or baseline["dtype"] != "f32"
            or baseline["array_dtype"] != "float32" or baseline["itemsize"] != 4
            or baseline["mem_bytes"] != OUTPUT_COUNT * 4):
        raise SystemExit(f"baseline output contract mismatch: {baseline}")
    if (candidate["name"] != CANDIDATE_OUTPUT or candidate["dtype"] != "bf16"
            or candidate["array_dtype"] != "uint16" or candidate["itemsize"] != 2
            or candidate["mem_bytes"] != OUTPUT_COUNT * 2):
        raise SystemExit(f"candidate output contract mismatch: {candidate}")


def make_cases(fixture_root):
    cases = []
    for stem, expected_file_sha, expected_raster_sha in FRAME_SPECS:
        path = fixture_root / f"{stem}.ppm"
        actual_file_sha = sha256_path(path)
        if actual_file_sha != expected_file_sha:
            raise SystemExit(f"{stem}: PPM file SHA mismatch: {actual_file_sha}")
        hwc = parse_p6(path)
        actual_raster_sha = sha256_bytes(hwc)
        if actual_raster_sha != expected_raster_sha:
            raise SystemExit(f"{stem}: PPM raster SHA mismatch: {actual_raster_sha}")
        nchw = hwc_to_nchw(hwc)
        cases.append({
            "name": stem,
            "source_ppm_sha256": actual_file_sha,
            "source_hwc_sha256": actual_raster_sha,
            "derived_nchw_sha256": sha256_bytes(nchw.tobytes()),
            "nchw": nchw,
        })
    hwc = sweep_hwc()
    nchw = hwc_to_nchw(hwc)
    cases.append({
        "name": "sweep_all256_rgb",
        "source_ppm_sha256": None,
        "source_hwc_sha256": sha256_bytes(hwc.tobytes()),
        "derived_nchw_sha256": sha256_bytes(nchw.tobytes()),
        "nchw": nchw,
    })
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--candidate", required=True)
    parser.add_argument("--fixture-root", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    baseline_sha = sha256_path(args.baseline)
    candidate_sha = sha256_path(args.candidate)
    if baseline_sha != "60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a":
        raise SystemExit(f"baseline model SHA mismatch: {baseline_sha}")

    baseline = cvi.Model(args.baseline, output_all_tensors=False)
    candidate = cvi.Model(args.candidate, output_all_tensors=False)
    baseline_desc = describe(baseline)
    candidate_desc = describe(candidate)
    check_input(baseline_desc, "baseline")
    check_input(candidate_desc, "candidate")
    check_outputs(baseline_desc, candidate_desc)

    cases = make_cases(args.fixture_root)
    results = []
    for case in cases:
        cpu_bf16 = cpu_truncated_bf16(case["nchw"])
        baseline_input = np.asarray(baseline.inputs[0].data).reshape(-1)
        baseline_input[:] = cpu_bf16.reshape(-1)
        baseline_handoff = int(np.count_nonzero(baseline_input != cpu_bf16.reshape(-1)))
        baseline.forward()
        baseline_out = snapshot(baseline)[BASELINE_OUTPUT]
        baseline_f32 = np.asarray(baseline_out, dtype=np.float32).reshape(-1)

        candidate_input = np.asarray(candidate.inputs[0].data).reshape(-1)
        candidate_input[:] = cpu_bf16.reshape(-1)
        candidate_handoff = int(np.count_nonzero(candidate_input != cpu_bf16.reshape(-1)))
        candidate.forward()
        candidate_out = snapshot(candidate)[CANDIDATE_OUTPUT]
        candidate_bf16 = np.asarray(candidate_out, dtype=np.uint16).reshape(-1)
        candidate_expanded = bf16_to_float32(candidate_bf16)

        if baseline_f32.size != OUTPUT_COUNT or candidate_bf16.size != OUTPUT_COUNT:
            raise SystemExit(f"{case['name']}: output element count mismatch")
        baseline_bits = baseline_f32.view(np.uint32)
        expanded_bits = candidate_expanded.view(np.uint32)
        bit_diff = int(np.count_nonzero(baseline_bits != expanded_bits))
        nonfinite = (
            int(np.count_nonzero(~np.isfinite(baseline_f32)))
            + int(np.count_nonzero(~np.isfinite(candidate_expanded)))
        )
        result = {
            "name": case["name"],
            "source_hwc_sha256": case["source_hwc_sha256"],
            "derived_nchw_sha256": case["derived_nchw_sha256"],
            "cpu_bf16_sha256": sha256_bytes(cpu_bf16.astype("<u2").tobytes()),
            "baseline_handoff_diff": baseline_handoff,
            "candidate_handoff_diff": candidate_handoff,
            "baseline_fp32_sha256": sha256_bytes(baseline_bits.astype("<u4").tobytes()),
            "candidate_bf16_sha256": sha256_bytes(candidate_bf16.astype("<u2").tobytes()),
            "candidate_expanded_fp32_sha256": sha256_bytes(expanded_bits.astype("<u4").tobytes()),
            "elements": OUTPUT_COUNT,
            "bit_diff": bit_diff,
            "nonfinite": nonfinite,
            "negative_zero_baseline": int(np.count_nonzero(baseline_bits == 0x80000000)),
            "negative_zero_candidate": int(np.count_nonzero(expanded_bits == 0x80000000)),
        }
        results.append(result)
        print(
            f"{case['name']}: bit_diff={bit_diff} nonfinite={nonfinite} "
            f"baseline_handoff={baseline_handoff} candidate_handoff={candidate_handoff}"
        )

    report = {
        "baseline": {"path": args.baseline, "sha256": baseline_sha, "tensors": baseline_desc},
        "candidate": {"path": args.candidate, "sha256": candidate_sha, "tensors": candidate_desc},
        "fixture_root": str(args.fixture_root),
        "case_count": len(results),
        "cases": results,
        "summary": {
            "elements_per_case": OUTPUT_COUNT,
            "total_elements": OUTPUT_COUNT * len(results),
            "bit_diff": sum(item["bit_diff"] for item in results),
            "nonfinite": sum(item["nonfinite"] for item in results),
            "baseline_handoff_diff": sum(item["baseline_handoff_diff"] for item in results),
            "candidate_handoff_diff": sum(item["candidate_handoff_diff"] for item in results),
        },
    }
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    summary = report["summary"]
    if (len(results) != 8 or summary["bit_diff"] or summary["nonfinite"]
            or summary["baseline_handoff_diff"] or summary["candidate_handoff_diff"]):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
