"""@file npu_armor_datasets.py
@brief 生成 NPU 装甲模型的校准集、验证帧与 ONNX 参考输出，并导出板端回放用的原始 RGB24。
@note 在 WSL 的 tpu-mlir venv 中运行；校准帧与验证帧互不相交。
"""

import argparse
import hashlib
import json
from pathlib import Path

NET_W, NET_H = 640, 480
PAD = 124
VALIDATION_FRAMES = (6, 300, 700, 1100, 1400, 1600)
VALIDATION_FRAME = 842
VALIDATION_GUARD = 60


def sha256_file(path):
    """返回文件 SHA-256；分块读取，避免把视频或模型整体载入内存。"""
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def exclusion_intervals(frame_count, validation_frames, timing_frame, guard):
    """返回 heldout 各自 [frame-guard, frame+guard] 闭区间的有效视频范围。"""
    if frame_count <= 0:
        raise ValueError("video frame count must be positive")
    if guard < 0:
        raise ValueError("validation guard must be non-negative")
    heldout = tuple(sorted(set((*validation_frames, timing_frame))))
    for frame in heldout:
        if frame < 0 or frame >= frame_count:
            raise ValueError(
                f"heldout frame {frame} is outside video range [0, {frame_count - 1}]"
            )
    return [
        {
            "frame": frame,
            "start": max(0, frame - guard),
            "end": min(frame_count - 1, frame + guard),
        }
        for frame in heldout
    ]


def select_calibration_frames(
    frame_count,
    calibration_count,
    validation_frames=VALIDATION_FRAMES,
    timing_frame=VALIDATION_FRAME,
    guard=VALIDATION_GUARD,
):
    """从所有 heldout 闭邻域之外确定性地选择恰好 calibration_count 个唯一帧。"""
    if calibration_count <= 0:
        raise ValueError("calibration count must be positive")
    intervals = exclusion_intervals(
        frame_count, validation_frames, timing_frame, guard
    )
    excluded = {
        index
        for interval in intervals
        for index in range(interval["start"], interval["end"] + 1)
    }
    usable = [index for index in range(frame_count) if index not in excluded]
    if len(usable) < calibration_count:
        raise ValueError(
            f"only {len(usable)} usable frames after excluding validation/timing "
            f"neighborhoods; need exactly {calibration_count}"
        )
    # 取可用帧索引等宽桶的中心；排除区间会使源视频帧间距不固定。
    selected = [
        usable[((2 * index + 1) * len(usable)) // (2 * calibration_count)]
        for index in range(calibration_count)
    ]
    if len(set(selected)) != calibration_count:
        raise RuntimeError("calibration selection produced duplicate frames")
    return selected


def minimum_frame_distance(left, right):
    """两组非空帧号之间的最小绝对距离。"""
    return min(abs(lhs - rhs) for lhs in left for rhs in right)


def minimum_consecutive_spacing(frames):
    """有序帧号之间的最小间距；少于两帧时没有相邻帧间距。"""
    if len(frames) < 2:
        return None
    return min(right - left for left, right in zip(frames, frames[1:]))


def load_dependencies():
    """在需要时才导入图像与推理依赖，使 --help 不依赖 WSL venv。"""
    global cv2, np, ort
    import cv2 as cv2_module
    import numpy as numpy_module
    import onnxruntime as onnxruntime_module

    cv2, np, ort = cv2_module, numpy_module, onnxruntime_module


def letterbox(image_bgr):
    height, width = image_bgr.shape[:2]
    scale = min(NET_W / width, NET_H / height)
    resized_w = int(round(scale * width))
    resized_h = int(round(scale * height))
    resized = cv2.resize(image_bgr, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((NET_H, NET_W, 3), PAD, dtype=np.uint8)
    pad_x = (NET_W - resized_w) // 2
    pad_y = (NET_H - resized_h) // 2
    canvas[pad_y:pad_y + resized_h, pad_x:pad_x + resized_w] = resized
    return canvas


def to_tensor(canvas_bgr):
    rgb = cv2.cvtColor(canvas_bgr, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    return np.ascontiguousarray(np.transpose(rgb, (2, 0, 1))[None, ...])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, required=True)
    parser.add_argument("--video", type=Path, required=True)
    parser.add_argument("--onnx", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--calibration-count", type=int, default=64)
    args = parser.parse_args()

    load_dependencies()

    video_sha256 = sha256_file(args.video)
    onnx_sha256 = sha256_file(args.onnx)
    capture = cv2.VideoCapture(str(args.video))
    if not capture.isOpened():
        raise SystemExit(f"cannot open {args.video}")
    frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    try:
        calibration = select_calibration_frames(frame_count, args.calibration_count)
        intervals = exclusion_intervals(
            frame_count, VALIDATION_FRAMES, VALIDATION_FRAME, VALIDATION_GUARD
        )
    except ValueError as error:
        capture.release()
        raise SystemExit(str(error)) from error

    heldout = tuple(sorted(set((*VALIDATION_FRAMES, VALIDATION_FRAME))))
    excluded = {
        index
        for interval in intervals
        for index in range(interval["start"], interval["end"] + 1)
    }
    usable_count = frame_count - len(excluded)

    work = args.work_dir
    calibration_dir = work / "calibration"
    validation_dir = work / "validation"
    for directory in (calibration_dir, validation_dir):
        directory.mkdir(parents=True, exist_ok=True)
        for existing in directory.iterdir():
            existing.unlink()

    session = ort.InferenceSession(str(args.onnx), providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name
    output_name = session.get_outputs()[0].name

    calibration_set = set(calibration)
    validation_set = set(VALIDATION_FRAMES)
    last_requested = max(calibration_set | validation_set)
    calibration_entries = []
    validation_entries = []
    try:
        for index in range(last_requested + 1):
            ok, frame = capture.read()
            if not ok:
                raise SystemExit(
                    f"video ended at frame {index}; requested through frame {last_requested}"
                )
            if index in calibration_set:
                tensor = to_tensor(letterbox(frame))
                npz_path = calibration_dir / f"frame_{index:06d}.npz"
                np.savez(npz_path, images=tensor)
                calibration_entries.append(
                    {
                        "index": index,
                        "npz": npz_path.name,
                        "npz_sha256": sha256_file(npz_path),
                        "tensor_shape": list(tensor.shape),
                        "tensor_dtype": str(tensor.dtype),
                    }
                )
            if index in validation_set:
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                rgb_path = validation_dir / f"frame_{index:06d}_rgb.bin"
                rgb.astype("uint8").tofile(rgb_path)
                reference = session.run(
                    [output_name], {input_name: to_tensor(letterbox(frame))}
                )[0]
                ref_path = validation_dir / f"frame_{index:06d}_ref.npz"
                np.savez(ref_path, **{output_name: reference})
                validation_entries.append(
                    {
                        "index": index,
                        "rgb": rgb_path.name,
                        "rgb_sha256": sha256_file(rgb_path),
                        "ref": ref_path.name,
                        "ref_sha256": sha256_file(ref_path),
                        "width": int(rgb.shape[1]),
                        "height": int(rgb.shape[0]),
                    }
                )
    finally:
        capture.release()

    summary = {
        "video": str(args.video),
        "video_sha256": video_sha256,
        "onnx": str(args.onnx),
        "onnx_sha256": onnx_sha256,
        "frame_count": frame_count,
        "calibration_count": len(calibration),
        "calibration_step": None,
        "calibration_step_semantics": "not fixed; selected at centers of equal buckets over usable frame indices",
        "calibration_frames": calibration,
        "calibration_selection": {
            "method": "center of equal buckets over usable frame indices",
            "requested_count": args.calibration_count,
            "unique_count": len(set(calibration)),
            "usable_frame_count": usable_count,
        },
        "validation_frames": list(VALIDATION_FRAMES),
        "timing_frame": VALIDATION_FRAME,
        "excluded_validation_frame": VALIDATION_FRAME,
        "guard_frames": VALIDATION_GUARD,
        "guard_semantics": "closed interval [heldout - guard, heldout + guard]",
        "excluded_frames": list(heldout),
        "excluded_intervals": intervals,
        "minimum_frame_distances": {
            "calibration_to_validation": minimum_frame_distance(
                calibration, VALIDATION_FRAMES
            ),
            "calibration_to_timing": minimum_frame_distance(
                calibration, (VALIDATION_FRAME,)
            ),
            "calibration_to_all_heldout": minimum_frame_distance(
                calibration, heldout
            ),
            "consecutive_calibration": minimum_consecutive_spacing(calibration),
        },
        "groups": {
            "calibration": {
                "purpose": "INT8 weight calibration",
                "frames": calibration,
            },
            "validation": {
                "purpose": "fixed heldout comparison",
                "frames": list(VALIDATION_FRAMES),
            },
            "timing": {
                "purpose": "fixed timing replay",
                "frames": [VALIDATION_FRAME],
            },
        },
        "preprocessing": {
            "source_color": "BGR video frame",
            "network_color": "RGB",
            "layout": "NCHW",
            "dtype": "float32",
            "normalization": "value / 255, range [0,1]",
            "resize": "bilinear",
            "letterbox": "keep ratio, centered padding",
            "network_width": NET_W,
            "network_height": NET_H,
            "pad_value_bgr": PAD,
        },
        "letterbox": {"net_w": NET_W, "net_h": NET_H, "pad_value_bgr": PAD},
        "npz_key": "images",
        "calibration_entries": calibration_entries,
        "validation_entries": validation_entries,
        "independence_note": (
            "Calibration and heldout frames are sample-disjoint and time-guarded "
            "within one source video; they are not cross-scene or "
            "deployment-independent validation data."
        ),
    }
    (work / "dataset-manifest.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: v for k, v in summary.items() if k != "validation_entries"},
                     indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
