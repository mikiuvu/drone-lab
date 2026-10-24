"""@file summarize_npu_optimization.py
@brief 从原始计时与验证 JSON 汇总固定的 native bf16 输入证据文件，供集成方按指定批次导入。
@note 所有数值都由本脚本读取原始文件计算，不手工抄写；同一批次的基线与候选来自同一次运行。
"""

import argparse
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
FRAME_TAGS = ("frame_000006", "frame_000300", "frame_000700",
              "frame_001100", "frame_001400", "frame_001600")
STAGE_KEYS = ("preprocess", "forward", "decode", "output_copy")


def sha256_of(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def timing_metrics(timing):
    """一次计时运行的阶段指标与闭合量。"""
    stages = {key: timing["stage_ms"][key] for key in STAGE_KEYS
              if timing["stage_ms"].get(key) is not None}
    return {
        "model": timing["model"],
        "input_tensor_fmt": timing["input_tensor_fmt"],
        "input_tensor_count": timing["input_tensor_count"],
        "input_tensor_mem_size": timing["input_tensor_mem_size"],
        "input_write": timing["input_write"],
        "iterations": timing["iterations"],
        "warmup": timing["warmup"],
        "stage_ms": {key: {"mean": value["mean"], "median": value["median"],
                           "p95": value["p95"], "p99": value["p99"], "max": value["max"],
                           "stdev": value["stdev"]}
                     for key, value in stages.items()},
        "stage_sum_mean_ms": timing["stage_sum_mean_ms"],
        "other_overhead_ms": timing["other_overhead_ms"],
        "end_to_end": timing["end_to_end"],
        "process_cpu": timing["process_cpu"],
        "machine_cpu": timing["machine_cpu"],
        "rss_kb": timing["rss_kb"],
        "thermal_millideg_c": timing["sampled_points_not_peaks"]["thermal_millideg_c"],
        "detection_count": timing["detection_count"],
        "detections": [{"class_id": item["class_id"], "color_id": item["color_id"],
                        "score": item["score"], "points": item["points"]}
                       for item in timing["detections"]],
    }


def delta(baseline, candidate):
    """候选相对同批次基线的差值，均为候选减基线。"""
    def stage(metrics, key):
        return metrics["stage_ms"][key]["mean"]

    base_frame = baseline["end_to_end"]["mean_frame_ms"]
    candidate_frame = candidate["end_to_end"]["mean_frame_ms"]
    return {
        "end_to_end_mean_frame_ms": candidate_frame - base_frame,
        "end_to_end_hz": candidate["end_to_end"]["hz"] - baseline["end_to_end"]["hz"],
        "end_to_end_hz_ratio": candidate["end_to_end"]["hz"] / baseline["end_to_end"]["hz"],
        "preprocess_ms": stage(candidate, "preprocess") - stage(baseline, "preprocess"),
        "forward_ms": stage(candidate, "forward") - stage(baseline, "forward"),
        "decode_ms": stage(candidate, "decode") - stage(baseline, "decode"),
        "output_copy_ms": stage(candidate, "output_copy") - stage(baseline, "output_copy"),
        "process_cpu_percent_of_wall": (candidate["process_cpu"]["percent_of_wall"]
                                        - baseline["process_cpu"]["percent_of_wall"]),
        "rss_peak_kb": candidate["rss_kb"]["peak"] - baseline["rss_kb"]["peak"],
        "input_tensor_mem_size_bytes": (candidate["input_tensor_mem_size"]
                                        - baseline["input_tensor_mem_size"]),
    }


def frame_verification(run_dir, baseline_tag, candidate_tag):
    """板端同输入 6 帧：输出张量位模式与检测结果一致性。"""
    entries = []
    for tag in FRAME_TAGS:
        baseline_bin = run_dir / f"{baseline_tag}_{tag}_output.bin"
        candidate_bin = run_dir / f"{candidate_tag}_{tag}_output.bin"
        baseline_hash = sha256_of(baseline_bin)
        candidate_hash = sha256_of(candidate_bin)
        baseline_bytes = baseline_bin.read_bytes()
        candidate_bytes = candidate_bin.read_bytes()
        different = 0
        if baseline_bytes != candidate_bytes:
            import numpy as np

            left = np.frombuffer(baseline_bytes, dtype="<f4").view("<u4")
            right = np.frombuffer(candidate_bytes, dtype="<f4").view("<u4")
            different = int((left != right).sum())
        baseline_json = load_json(run_dir / f"{baseline_tag}_{tag}.json")
        candidate_json = load_json(run_dir / f"{candidate_tag}_{tag}.json")
        entries.append({
            "frame": tag,
            "baseline_sha256": baseline_hash,
            "candidate_sha256": candidate_hash,
            "bytes": len(baseline_bytes),
            "bit_different_elements": different,
            "baseline_detection_count": baseline_json["detection_count"],
            "candidate_detection_count": candidate_json["detection_count"],
            "detections_equal": (baseline_json["detections"] == candidate_json["detections"]),
        })
    return {
        "frames": entries,
        "all_bitwise_identical": all(entry["bit_different_elements"] == 0 for entry in entries),
        "all_detections_equal": all(entry["detections_equal"] for entry in entries),
        "detection_counts": [entry["candidate_detection_count"] for entry in entries],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board-run", type=Path, required=True,
                        help="最终采用批次的运行目录（含 manifest.json 与分模型计时 JSON）")
    parser.add_argument("--host-verification", type=Path, required=True)
    parser.add_argument("--conversion-report", type=Path, required=True)
    parser.add_argument("--control", action="append", default=[],
                        help="name=dir，附带的同 binary 控制组")
    parser.add_argument("--baseline-tag", default="bf16")
    parser.add_argument("--candidate-tag", default="bf16in")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    manifest = load_json(args.board_run / "manifest.json")
    baseline = timing_metrics(load_json(args.board_run / f"{args.baseline_tag}_timing.json"))
    candidate = timing_metrics(load_json(args.board_run / f"{args.candidate_tag}_timing.json"))
    controls = {}
    for item in args.control:
        name, _, directory = item.partition("=")
        directory = Path(directory)
        timing_files = sorted(directory.glob("*_timing.json"))
        if len(timing_files) != 1:
            raise SystemExit(f"control {name} must contain exactly one timing JSON")
        controls[name.strip()] = timing_metrics(load_json(timing_files[0]))

    host = load_json(args.host_verification)
    conversion = load_json(args.conversion_report)
    candidate_variant = next(iter(conversion["variants"]))
    evidence = {
        "schema": "npu-optimization-evidence/1",
        "generated_by": "scripts/summarize_npu_optimization.py",
        "adopted_batch": {
            "board_run_dir": str(args.board_run),
            "board_run_stamp": re.search(r"\d{8}-\d{6}", str(args.board_run)).group(0),
            "measurement": "离线固定帧回放，单进程常驻，200 次循环、10 次预热",
            "baseline_tag": args.baseline_tag,
            "candidate_tag": args.candidate_tag,
            "baseline": baseline,
            "candidate": candidate,
            "delta_candidate_minus_baseline": delta(baseline, candidate),
        },
        "controls_same_runner": controls,
        "board_frame_verification": frame_verification(args.board_run, args.baseline_tag,
                                                       args.candidate_tag),
        "artifacts": {
            "runner": manifest["runner"],
            "models": manifest["models"],
            "timing_frame": manifest["timing_frame"],
            "validation_frames": manifest["validation_frames"],
            "remote_hashes_verified": manifest["remote_hashes_verified"],
            "input_write": manifest["input_write"],
            "preflight": manifest["preflight"],
            "postflight": manifest["postflight"],
        },
        "candidate_conversion": {
            "report": str(args.conversion_report),
            "upstream_commit": conversion["upstream_commit"],
            "onnx": conversion["onnx"],
            "variant": candidate_variant,
            "model": conversion["variants"][candidate_variant],
        },
        "host_verification": {
            "path": str(args.host_verification),
            "baseline_model": host["baseline_model"],
            "candidate_model": host["candidate_model"],
            "input_cast_rule": host["input_cast_rule"],
            "frames": [{"frame": entry["frame"], "rgb_sha256": entry["rgb_sha256"],
                        "candidate_vs_baseline": entry["candidate_vs_baseline"],
                        "baseline_vs_onnx": entry.get("baseline_vs_onnx")}
                       for entry in host["frames"]],
            "sweep": host.get("sweep"),
            "bit_exact_checks": host["bit_exact_checks"],
            "mismatched_frames": host["mismatched_frames"],
        },
        "device": {
            "before": (args.board_run / "device-before.txt").read_text(encoding="utf-8"),
            "after": (args.board_run / "device-after.txt").read_text(encoding="utf-8"),
        },
        "remote_sha256": (args.board_run / "remote-sha256.txt").read_text(encoding="utf-8"),
        "sources": [str(args.board_run / name) for name in
                    ("manifest.json", f"{args.baseline_tag}_timing.json",
                     f"{args.candidate_tag}_timing.json", "device-before.txt",
                     "device-after.txt", "remote-sha256.txt")]
                   + [str(args.host_verification), str(args.conversion_report)],
    }

    args.output.parent.mkdir(parents=True, exist_ok=True)
    # 明确 LF：仓库 *.json 为 text eol=lf，本地字节与入库 blob 必须一致，避免哈希对不上。
    args.output.write_text(json.dumps(evidence, indent=2, ensure_ascii=False) + "\n",
                           encoding="utf-8", newline="\n")
    print(f"written={args.output}")
    print(f"baseline e2e={baseline['end_to_end']['mean_frame_ms']:.3f} ms "
          f"candidate e2e={candidate['end_to_end']['mean_frame_ms']:.3f} ms "
          f"hz_ratio={evidence['adopted_batch']['delta_candidate_minus_baseline']['end_to_end_hz_ratio']:.4f}")
    print(f"board frames bitwise identical={evidence['board_frame_verification']['all_bitwise_identical']} "
          f"detections equal={evidence['board_frame_verification']['all_detections_equal']}")


if __name__ == "__main__":
    main()
