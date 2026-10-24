"""@file compare_npu_tensors.py
@brief 按 v8-21 输出分组比较板端 cvimodel 张量与 ONNX 参考，避免大坐标值掩盖概率量化塌缩。
@note 分组为颜色 4、类别 9、关键点 8；同时给出高分候选的类别一致性与保留检测数。
"""

import argparse
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FEATURES = 21
CANDIDATES = 6300
GROUPS = {"color": (0, 4), "class": (4, 13), "keypoint": (13, 21)}


def group_metrics(board, reference):
    metrics = {}
    for name, (begin, end) in GROUPS.items():
        difference = np.abs(board[begin:end, :] - reference[begin:end, :])
        left = board[begin:end, :].reshape(-1)
        right = reference[begin:end, :].reshape(-1)
        denominator = np.linalg.norm(left) * np.linalg.norm(right)
        metrics[name] = {
            "max_abs_diff": float(difference.max()),
            "mean_abs_diff": float(difference.mean()),
            "p99_abs_diff": float(np.percentile(difference, 99)),
            "reference_range": [float(reference[begin:end, :].min()),
                                float(reference[begin:end, :].max())],
            "cosine": float(np.dot(left, right) / denominator) if denominator > 0 else 0.0,
        }
    return metrics


def high_score_agreement(board, reference, threshold):
    class_scores = reference[4:13, :]
    best = class_scores.argmax(axis=0)
    best_score = class_scores.max(axis=0)
    selected = np.where(best_score > threshold)[0]
    if selected.size == 0:
        return {"candidates": 0, "class_match": 0, "class_match_ratio": None,
                "board_score_mean": None, "reference_score_mean": None}
    board_best = board[4:13, :].argmax(axis=0)
    matches = int(np.sum(board_best[selected] == best[selected]))
    return {
        "candidates": int(selected.size),
        "class_match": matches,
        "class_match_ratio": matches / float(selected.size),
        "board_score_mean": float(board[4:13, selected].max(axis=0).mean()),
        "reference_score_mean": float(best_score[selected].mean()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--validation-dir", type=Path,
                        default=ROOT / "build/npu-handoff/tpumlir/validation")
    parser.add_argument("--score-threshold", type=float, default=0.5)
    args = parser.parse_args()

    report = {"run_dir": str(args.run_dir), "models": {}}
    for model_json in sorted(args.run_dir.glob("*_frame_*.json")):
        model, _, tag = model_json.stem.partition("_frame_")
        tag = "frame_" + tag
        output_bin = args.run_dir / f"{model}_{tag}_output.bin"
        reference_npz = args.validation_dir / f"{tag}_ref.npz"
        if not output_bin.is_file() or not reference_npz.is_file():
            continue

        reference = np.load(reference_npz)["output0"].astype(np.float64).reshape(FEATURES, CANDIDATES)
        board = np.fromfile(output_bin, dtype=np.float32).astype(np.float64).reshape(FEATURES, CANDIDATES)
        runner = json.loads(model_json.read_text(encoding="utf-8"))

        entry = report["models"].setdefault(model, {})
        entry[tag] = {
            "groups": group_metrics(board, reference),
            "high_score": high_score_agreement(board, reference, args.score_threshold),
            "detection_count": runner.get("detection_count"),
            "detections": [
                {"class_id": item["class_id"], "color_id": item["color_id"],
                 "score": item["score"], "points": item["points"]}
                for item in runner.get("detections", [])
            ],
        }

    print(json.dumps(report, indent=2, ensure_ascii=False))
    target = args.run_dir / "tensor-comparison.json"
    target.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"written={target}")


if __name__ == "__main__":
    main()
