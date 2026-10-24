"""@file npu_armor_datasets.py
@brief 生成 NPU 装甲模型的校准集、验证帧与 ONNX 参考输出，并导出板端回放用的原始 RGB24。
@note 在 WSL 的 tpu-mlir venv 中运行；校准帧与验证帧互不相交。
"""

import argparse
import json
from pathlib import Path

NET_W, NET_H = 640, 480
PAD = 124
VALIDATION_FRAMES = (6, 300, 700, 1100, 1400, 1600)
VALIDATION_FRAME = 842
VALIDATION_GUARD = 60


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

    work = args.work_dir
    calibration_dir = work / "calibration"
    validation_dir = work / "validation"
    for directory in (calibration_dir, validation_dir):
        directory.mkdir(parents=True, exist_ok=True)
        for existing in directory.iterdir():
            existing.unlink()

    capture = cv2.VideoCapture(str(args.video))
    if not capture.isOpened():
        raise SystemExit(f"cannot open {args.video}")
    frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))

    # 校准帧：在排除验证帧附近后按等间隔取样，与已测模型使用的集合一致。
    usable = [index for index in range(frame_count)
              if abs(index - VALIDATION_FRAME) > VALIDATION_GUARD]
    step = max(1, len(usable) // args.calibration_count)
    calibration = usable[::step][:args.calibration_count]
    for index in calibration:
        capture.set(cv2.CAP_PROP_POS_FRAMES, index)
        ok, frame = capture.read()
        if not ok:
            raise SystemExit(f"cannot read frame {index}")
        np.savez(calibration_dir / f"frame_{index:06d}.npz", images=to_tensor(letterbox(frame)))

    session = ort.InferenceSession(str(args.onnx), providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name
    output_name = session.get_outputs()[0].name

    entries = []
    for index in VALIDATION_FRAMES:
        capture.set(cv2.CAP_PROP_POS_FRAMES, index)
        ok, frame = capture.read()
        if not ok:
            raise SystemExit(f"cannot read frame {index}")
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        rgb_path = validation_dir / f"frame_{index:06d}_rgb.bin"
        rgb.astype("uint8").tofile(rgb_path)
        reference = session.run([output_name], {input_name: to_tensor(letterbox(frame))})[0]
        ref_path = validation_dir / f"frame_{index:06d}_ref.npz"
        np.savez(ref_path, **{output_name: reference})
        entries.append({"index": index, "rgb": rgb_path.name, "ref": ref_path.name,
                        "width": int(rgb.shape[1]), "height": int(rgb.shape[0])})
    capture.release()

    summary = {
        "video": str(args.video),
        "onnx": str(args.onnx),
        "frame_count": frame_count,
        "calibration_step": step,
        "calibration_frames": calibration,
        "validation_frames": list(VALIDATION_FRAMES),
        "excluded_validation_frame": VALIDATION_FRAME,
        "guard_frames": VALIDATION_GUARD,
        "letterbox": {"net_w": NET_W, "net_h": NET_H, "pad_value_bgr": PAD},
        "npz_key": "images",
        "validation_entries": entries,
    }
    (work / "dataset-manifest.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: v for k, v in summary.items() if k != "validation_entries"},
                     indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
