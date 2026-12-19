"""@file compare_board_outputs.py
@brief 汇总板端数据：A/B 两轮输出张量逐帧等价、solo 200/10 分阶段耗时，以及共存窗口与定位指标。
@note 只读本目录下的原始 JSON、事件文件与 *_output.bin，结果写入 compare-report.json。
      每份输出张量必须为 529200 B 且全部为有限 fp32，每份报告 decode_ok 必须为 true；
      任一输出或检测不等、共存窗口/校验/清理不成立时，写完报告后以非零状态退出。
"""

import array
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
AB_FORWARD = "ab-20261024-204144"
AB_REVERSED = "ab-reversed-20261024-204444"
COEXISTENCE = {"bf16": "co-bf16-20261024-204649", "uint8": "co-uint8-20261024-204828"}
MODELS = ("bf16", "uint8")
FRAMES = ("000006", "000300", "000700", "001100", "001400", "001600")
EXPECTED_OUTPUT_BYTES = 529200
EXPECTED_OUTPUT_FLOATS = 132300
FAILURES = []


def fail(reason):
    FAILURES.append(reason)


def output_bin_view(path):
    """按 fp32 读取输出张量：核对字节数与元素数，并确认全部为有限值。"""
    data = path.read_bytes()
    view = {"bytes": len(data), "bytes_ok": len(data) == EXPECTED_OUTPUT_BYTES,
            "floats": 0, "floats_ok": False, "all_finite": False}
    if len(data) % 4 == 0 and data:
        values = array.array("f")
        values.frombytes(data)
        view["floats"] = len(values)
        view["floats_ok"] = len(values) == EXPECTED_OUTPUT_FLOATS
        view["all_finite"] = all(math.isfinite(value) for value in values)
    if not (view["bytes_ok"] and view["floats_ok"] and view["all_finite"]):
        fail(f"{path.name}: bytes={view['bytes']} floats={view['floats']} "
             f"all_finite={view['all_finite']}")
    return view


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def dump_path(run_dir, model, frame):
    name = f"{model}_timing_output.bin" if frame == "timing" else f"{model}_frame_{frame}_output.bin"
    return run_dir / name


def report_path(run_dir, model, frame):
    name = f"{model}_timing.json" if frame == "timing" else f"{model}_frame_{frame}.json"
    return run_dir / name


def stage_view(report):
    stage = report.get("stage_ms", {})
    return {
        "input_prepare_ms_mean": stage.get("input_prepare", {}).get("mean"),
        "preprocess_ms_mean": stage.get("preprocess", {}).get("mean"),
        "forward_ms_mean": stage.get("forward", {}).get("mean"),
        "decode_ms_mean": stage.get("decode", {}).get("mean"),
        "output_copy_ms_mean": stage.get("output_copy", {}).get("mean"),
        "end_to_end_ms_mean": report.get("end_to_end", {}).get("mean_frame_ms"),
        "hz": report.get("end_to_end", {}).get("hz"),
        "process_cpu_percent_of_wall": report.get("process_cpu", {}).get("percent_of_wall"),
        "process_cpu_total_s": report.get("process_cpu", {}).get("total_s"),
        "peak_rss_kb": report.get("rss_kb", {}).get("peak"),
        "thermal_millideg_c": report.get("sampled_points_not_peaks", {}).get("thermal_millideg_c"),
        "detection_count": report.get("detection_count"),
        "decode_ok": report.get("decode_ok"),
    }


def equivalence(run_dir, frames):
    """逐帧核对两模型的输出张量字节与解码结果。"""
    result = {"run": run_dir.name, "frames": {}, "timing_frame": None}
    for frame in frames + ("timing",):
        entry = {}
        for model in MODELS:
            path = dump_path(run_dir, model, frame)
            report = load(report_path(run_dir, model, frame))
            entry[f"{model}_sha256"] = sha256(path)
            entry[f"{model}_bytes"] = path.stat().st_size
            entry[f"{model}_detections"] = report.get("detections")
            entry[f"{model}_decode_ok"] = report.get("decode_ok")
            entry[f"{model}_output"] = output_bin_view(path)
            if report.get("decode_ok") is not True:
                fail(f"{path.name}: decode_ok={report.get('decode_ok')} "
                     f"error={report.get('decode_error')}")
        entry["output_bin_equal"] = entry["bf16_sha256"] == entry["uint8_sha256"]
        entry["detections_equal"] = entry["bf16_detections"] == entry["uint8_detections"]
        entry["decode_ok_equal"] = entry["bf16_decode_ok"] == entry["uint8_decode_ok"]
        if not entry["output_bin_equal"]:
            fail(f"{run_dir.name}/{frame}: output bin differs "
                 f"(bf16 {entry['bf16_sha256'][:16]} vs uint8 {entry['uint8_sha256'][:16]})")
        if not entry["detections_equal"]:
            fail(f"{run_dir.name}/{frame}: detections differ")
        if frame == "timing":
            result["timing_frame"] = entry
        else:
            result["frames"][frame] = entry
    result["all_output_bins_equal"] = (
        all(item["output_bin_equal"] for item in result["frames"].values())
        and result["timing_frame"]["output_bin_equal"])
    result["all_detections_equal"] = (
        all(item["detections_equal"] for item in result["frames"].values())
        and result["timing_frame"]["detections_equal"])
    return result


def solo_table(run_dir):
    return {model: stage_view(load(report_path(run_dir, model, "timing"))) for model in MODELS}


def window_inside(outer, inner):
    """inner 的 CLOCK_MONOTONIC 窗口是否严格包含在 outer 内。"""
    outer_begin = next(item["ns"] for item in outer if item["event"] == "begin")
    outer_end = next(item["ns"] for item in outer if item["event"] == "end")
    inner_begin = next(item["ns"] for item in inner if item["event"] == "begin")
    inner_end = next(item["ns"] for item in inner if item["event"] == "end")
    return {"outer_begin_ns": outer_begin, "outer_end_ns": outer_end,
            "inner_begin_ns": inner_begin, "inner_end_ns": inner_end,
            "strictly_inside": outer_begin < inner_begin and inner_end < outer_end}


def coexistence_view(tag):
    manifest = load(ROOT / COEXISTENCE[tag] / "manifest.json")
    runs = manifest["runs"]
    npu = runs["concurrent_npu"]
    localization = runs["concurrent_localization"]
    loc_view = localization["view"]
    machine_cpu = manifest["derived"]["concurrent_machine_cpu"]
    window = window_inside(localization["events"], npu["events"])
    checks = manifest["checks"]
    cleanup_verified = manifest["cleanup_verified"]
    solo_output = ROOT / COEXISTENCE[tag] / "solo-output.bin"
    co_output = ROOT / COEXISTENCE[tag] / "co-output.bin"
    solo_sha = sha256(solo_output)
    co_sha = sha256(co_output)
    if checks.get("valid") is not True:
        fail(f"{COEXISTENCE[tag]}: checks.valid != true")
    if not window["strictly_inside"]:
        fail(f"{COEXISTENCE[tag]}: NPU steady window not strictly inside localization loop")
    if cleanup_verified is not True:
        fail(f"{COEXISTENCE[tag]}: cleanup_verified != true")
    if solo_sha != co_sha:
        fail(f"{COEXISTENCE[tag]}: solo/co output bin differs")
    return {
        "run": COEXISTENCE[tag],
        "npu_input_tensor_fmt": npu["view"]["input_tensor_fmt"],
        "npu_input_write": npu["view"]["input_write"],
        "npu_forward_ms_mean": npu["view"]["forward_ms_mean"],
        "npu_end_to_end_ms_mean": npu["view"]["end_to_end"]["mean_frame_ms"],
        "npu_hz": npu["view"]["end_to_end"]["hz"],
        "npu_process_cpu_percent_of_wall": npu["view"]["process_cpu"]["percent_of_wall"],
        "npu_peak_rss_kb": npu["view"]["rss_kb"]["peak"],
        "npu_detections": npu["view"]["detections"],
        "machine_cpu_busy_percent_sampling_window": machine_cpu["busy_percent"],
        "machine_cpu_busy_ticks": machine_cpu["busy_ticks"],
        "machine_cpu_total_ticks": machine_cpu["total_ticks"],
        "machine_cpu_window_s": machine_cpu["board_uptime_span_s"],
        "outputs": {
            "solo_output": dict(output_bin_view(solo_output), sha256=solo_sha),
            "co_output": dict(output_bin_view(co_output), sha256=co_sha),
            "solo_co_sha256_equal": solo_sha == co_sha,
        },
        "solo_npu": {key: runs["solo_npu"]["view"][key] for key in
                     ("input_tensor_fmt", "input_write", "forward_ms_mean", "detections")},
        "localization": {
            "ticks_per_second": loc_view["loop"]["ticks_per_second"],
            "wall_s": loc_view["loop"]["wall_s"],
            "over_budget_ticks": loc_view["loop"]["compute_over_budget_ticks"],
            "estimator_ms_p99": loc_view["timing"]["estimator_ms"]["p99"],
            "estimator_ms_mean": loc_view["timing"]["estimator_ms"]["mean"],
            "budget_ms": loc_view["timing"]["budget_ms"],
            "xy_rmse_m": loc_view["xy_rmse_m"],
            "max_xy_error_m": loc_view["max_xy_error_m"],
            "samples": loc_view["samples"],
            "tof_frames": loc_view["tof_frames"],
            "tof_fused_accepted": loc_view["tof_fused_accepted"],
            "tof_fingerprint_fnv1a64": loc_view["tof_fingerprint_fnv1a64"],
            "input_fingerprint_fnv1a64": loc_view["input_fingerprint_fnv1a64"],
            "peak_rss_kib": loc_view["memory"]["peak_rss_kib"],
        },
        "solo_localization": {
            "ticks_per_second": runs["solo_localization"]["view"]["loop"]["ticks_per_second"],
            "estimator_ms_p99": runs["solo_localization"]["view"]["timing"]["estimator_ms"]["p99"],
        },
        "window": window,
        "checks": checks,
        "cleanup_verified": cleanup_verified,
    }


def main():
    report = {
        "frames": list(FRAMES),
        "equivalence_forward_order": equivalence(ROOT / AB_FORWARD, FRAMES),
        "equivalence_reversed_order": equivalence(ROOT / AB_REVERSED, ("000006",)),
        "solo_200_10_forward_order": solo_table(ROOT / AB_FORWARD),
        "solo_200_10_reversed_order": solo_table(ROOT / AB_REVERSED),
        "coexistence": {tag: coexistence_view(tag) for tag in ("bf16", "uint8")},
    }
    output = ROOT / "compare-report.json"
    output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"output={output}")
    print("forward  all_output_bins_equal="
          f"{report['equivalence_forward_order']['all_output_bins_equal']} "
          f"all_detections_equal={report['equivalence_forward_order']['all_detections_equal']}")
    print("reversed all_output_bins_equal="
          f"{report['equivalence_reversed_order']['all_output_bins_equal']} "
          f"all_detections_equal={report['equivalence_reversed_order']['all_detections_equal']}")
    for order in ("solo_200_10_forward_order", "solo_200_10_reversed_order"):
        for model in MODELS:
            view = report[order][model]
            print(f"{order} {model}: pre={view['preprocess_ms_mean']} fwd={view['forward_ms_mean']} "
                  f"e2e={view['end_to_end_ms_mean']} hz={view['hz']} "
                  f"cpu%={view['process_cpu_percent_of_wall']} rss_peak={view['peak_rss_kb']}")
    for tag in ("bf16", "uint8"):
        view = report["coexistence"][tag]
        print(f"co {tag}: npu_hz={view['npu_hz']} npu_cpu%={view['npu_process_cpu_percent_of_wall']} "
              f"machine_cpu%={view['machine_cpu_busy_percent_sampling_window']:.4f} "
              f"loc_hz={view['localization']['ticks_per_second']} "
              f"loc_p99={view['localization']['estimator_ms_p99']} "
              f"inside={view['window']['strictly_inside']} valid={view['checks']['valid']}")
    if FAILURES:
        print(f"FAILURES={len(FAILURES)}")
        for reason in FAILURES:
            print("  " + reason)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
