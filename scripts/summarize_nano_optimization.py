"""汇总 Nano 周期学习 A/B 测量，并对齐历史滑轨真值计算预测误差。"""
import argparse
import bisect
import hashlib
import json
import statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def percentile(values, fraction):
    return sorted(values)[int(fraction * (len(values) - 1))]


def accuracy(row, poses, truth, confidence=0, first_cycle_only=False):
    stamps = sorted(truth)
    first, span = poses[0]["sim_time_us"], poses[-1]["sim_time_us"] - poses[0]["sim_time_us"] + 100000
    errors = []
    for p in row.get("periodic_prediction_trace", []):
        if p["confidence"] < confidence:
            continue
        if first_cycle_only and p["time_us"] - 1000000 >= span:
            continue
        stamp = first + (p["time_us"] - 1000000) % span
        right = bisect.bisect_left(stamps, stamp)
        if right == 0 or right == len(stamps):
            continue
        lo, hi = stamps[right - 1], stamps[right]
        if hi - lo > 100000:
            continue
        expected = truth[lo] + (truth[hi] - truth[lo]) * (stamp - lo) / (hi - lo)
        errors.append(abs(p["y_m"] - expected))
    if not errors:
        return {"samples": 0}
    return dict(samples=len(errors), median_mm=statistics.median(errors) * 1000,
                mean_mm=statistics.fmean(errors) * 1000, p95_mm=percentile(errors, .95) * 1000,
                max_mm=max(errors) * 1000)


def metrics(row):
    elapsed = row["elapsed_s"]
    return dict(camera_hz=row["stages"]["vision_detect_pnp"]["samples"] / elapsed,
                navigation_hz=row["stages"]["navigation"]["samples"] / elapsed,
                imu_hz=row["stages"]["imu_predict"]["samples"] / elapsed,
                skipped_percent=100 * row["skipped_ticks"] / (row["completed_ticks"] + row["skipped_ticks"]),
                cpu_percent=row["process_cpu_percent"], tick_p99_ms=row["tick_work"]["p99_ms"],
                tick_max_ms=row["tick_work"]["max_ms"], peak_mib=row["peak_rss_kib"] / 1024,
                valid_predictions=row["stages"]["periodic_learning"]["accepted"],
                prediction_calls=row["stages"]["periodic_learning"]["samples"],
                final_ready=row["periodic_model_ready"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "logs/nano-optimization/final")
    parser.add_argument("--run", type=Path, default=ROOT / "simulation/runtime/run_20261010_201647")
    parser.add_argument("--output", type=Path, default=ROOT / "docs/nano-optimization-20261015.md")
    args = parser.parse_args()
    manifests = {key: read(args.results / key / "manifest.json") for key in
                 ("original-15hz", "synchronous-15hz", "asynchronous")}
    hashes = {key: {p["name"]: p["sha256"] for p in m["inputs"]} for key, m in manifests.items()}
    for name in ("armor.ppm", "guide.ppm", "terrain.f32", "poses.json"):
        if len({h[name] for h in hashes.values()}) != 1:
            raise ValueError("A/B input mismatch: " + name)
    if hashes["synchronous-15hz"]["algorithm_load_test"] != hashes["asynchronous"]["algorithm_load_test"]:
        raise ValueError("Synchronous/asynchronous binaries differ")
    original_manifest = read(ROOT / "logs/nano-algorithm/20261014-154336/manifest.json")
    original_binary = next(p["sha256"] for p in original_manifest["inputs"] if p["name"] == "algorithm_load_test")
    if original_binary != hashes["original-15hz"]["algorithm_load_test"]:
        raise ValueError("Original binary does not match baseline")
    poses = read(args.results / "asynchronous/poses.json")["poses"]
    truth_path = args.run / "armor_truth.jsonl"
    # armor_truth 记录 link 原点；板面中心 Y 的模型偏移与现有精度分析脚本一致。
    truth = {}
    for line in truth_path.read_text(encoding="utf-8").splitlines():
        p = json.loads(line)
        truth[p["sim_time_us"]] = p["y_m"] + .001205049455165863
    rows = {}
    for group, names in (("original-15hz", ["camera-15hz"]), ("synchronous-15hz", ["camera-15hz"]),
                         ("asynchronous", ["camera-5hz", "camera-15hz", "camera-30hz", "sustained-15hz"])):
        for name in names:
            row = read(args.results / group / (name + ".json"))
            if row["host_arch"] != "riscv64" or row["stopped_early"] or row["opencv_runtime"] != "4.9.0":
                raise ValueError("Incomplete board measurement: " + group + "/" + name)
            rows[group + "/" + name] = row
    summary = dict(measurement_dates={k: m["date"] for k, m in manifests.items()},
                   binary_hashes={k: v["algorithm_load_test"] for k, v in hashes.items()},
                   truth_sha256=hashlib.sha256(truth_path.read_bytes()).hexdigest(),
                   truth_center_offset_y_m=.001205049455165863, measurements={})
    for key, row in rows.items():
        summary["measurements"][key] = dict(metrics=metrics(row),
            accuracy={str(c): accuracy(row, poses, truth, c) for c in (0, .7, .85)},
            first_cycle_accuracy={str(c): accuracy(row, poses, truth, c, True) for c in (0, .7, .85)})
    equivalence = read(ROOT / "build/nano-optimization/search-equivalence.json")
    summary["search_equivalence"] = equivalence
    (args.results / "comparison.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    original = metrics(rows["original-15hz/camera-15hz"])
    asynchronous = metrics(rows["asynchronous/camera-15hz"])
    max_reduction = 100 * (1 - asynchronous["tick_max_ms"] / original["tick_max_ms"])
    lines = ["# Nano 周期学习优化测量", "", "测量日期：2026-10-15。", "",
             f'视觉配置 15 Hz 的 60 秒对照中，最长单轮从 {original["tick_max_ms"]:.2f} ms 降至 {asynchronous["tick_max_ms"]:.2f} ms，降低 {max_reduction:.1f}%；实际导航从 {original["navigation_hz"]:.2f} Hz 变为 {asynchronous["navigation_hz"]:.2f} Hz。组合负载仍未达到 50 Hz 导航。',
             "", "## 修改与验证", "",
             "周期学习使用独立快照在 nice=10 的工作线程中计算。控制线程保留实时样本，只接收完整的模型字段；消息锁不覆盖搜索计算，同时最多一份未完成任务，配置变化后丢弃旧任务。共享合入和本机观测均不触发同步搜索。",
             "", "搜索复用 48 个分桶的容量并预计算相对时间，对非负相位用减去整周期替代浮点取模，保留候选范围、步长、中位数、谐波判定及置信度门限。未通过验证的候选不覆盖已发布模板，连续两周期未验证的模型停止预测。",
             "", f'原搜索与复用分桶后的搜索对照了 {equivalence["compared_queries"]} 次查询，{equivalence["valid_pairs"]} 对共同有效预测的位置、速度、周期最大差值均为 0；额外拦截 {equivalence["stale_queries_guarded"]} 次过期预测。测试输入包括正弦、带噪三角波、停转和离群点/共享观测。后台和同步模式在相同带噪三角波快照上也通过了 1e-12 数值一致性断言。',
             "", "桌面 CMake 全量构建及 13 项 CTest 通过，包括周期模型、后台学习、定位、视觉、导航制导、队伍调度和 runner 高度消息测试。WSL 中 ThreadSanitizer 因 unexpected memory mapping 无法运行，未得到竞态检测结果。", "",
             "## 板端结果", "", "| 程序/配置 | 实际视觉 Hz | 实际导航 Hz | CPU % | 跳过槽位 % | 单轮 P99 ms | 最长单轮 ms | 内存峰值 MiB |",
             "|---|---:|---:|---:|---:|---:|---:|---:|"]
    labels = {"original-15hz/camera-15hz": "原程序 / 15 Hz / 60 s",
              "synchronous-15hz/camera-15hz": "分桶复用，同步 / 15 Hz / 60 s"}
    for key, row in rows.items():
        m = metrics(row)
        label = labels.get(key, "后台 / " + key.split("/")[1])
        lines.append(f'| {label} | {m["camera_hz"]:.2f} | {m["navigation_hz"]:.2f} | {m["cpu_percent"]:.1f} | {m["skipped_percent"]:.1f} | {m["tick_p99_ms"]:.2f} | {m["tick_max_ms"]:.2f} | {m["peak_mib"]:.1f} |')
    sustained = rows["asynchronous/sustained-15hz"]
    background = sustained["periodic_background"]
    max_temp = max(t for row in rows.values() for sample in row["resources"] for t in sample.get("temperatures_c", {}).values())
    lines += ["", "所有对照使用同一组 640×360 图像、地形和 2,093 条历史视觉观测，上传输入的 SHA-256 一致。优化后的同步/后台模式使用同一二进制，只有 --periodic-async 参数不同。CPU 包含后台线程；单轮耗时统计调用线程，不含周期等待。",
              "", f'180 秒后台测试完成 {background["completed"]} 次搜索，失败 {background["failed"]} 次、丢弃 {background["discarded"]} 次，搜索最长墙钟时间 {background["max_ms"]:.2f} ms；最高采样温度 {max_temp:.1f}°C。有效预测 {sustained["stages"]["periodic_learning"]["accepted"]}/{sustained["stages"]["periodic_learning"]["samples"]} 次，结束时模型就绪为 {str(sustained["periodic_model_ready"]).lower()}。',
              "", "搜索统计在测量窗口结束时读取；退出等待正在执行的搜索，这段等待不计入单轮或回放时长。",
              "", "## 预测与历史真值", "", "| 模式/15 Hz/60 s | 置信度下限 | 样本数 | 绝对误差中位 mm | P95 mm | 最大 mm |",
              "|---|---:|---:|---:|---:|---:|"]
    for group, label in (("synchronous-15hz", "同步"), ("asynchronous", "后台")):
        for confidence in (0, .7, .85):
            a = summary["measurements"][group + "/camera-15hz"]["accuracy"][str(confidence)]
            if not a["samples"]:
                raise ValueError("No accuracy samples: " + group)
            lines.append(f'| {label} | {confidence:.2f} | {a["samples"]} | {a["median_mm"]:.2f} | {a["p95_mm"]:.2f} | {a["max_mm"]:.2f} |')
    span_s = (poses[-1]["sim_time_us"] - poses[0]["sim_time_us"] + 100000) / 1e6
    lines += ["", f"观测序列每 {span_s:.3f} s 跳回起点，运动相位在循环交界处不连续。上表保留这些交界处的全部有效预测；下面单列首次连续回放、置信度 ≥0.7 的误差。", "",
              "| 首次连续回放 | 样本数 | 绝对误差中位 mm | P95 mm | 最大 mm |", "|---|---:|---:|---:|---:|"]
    for group, label in (("synchronous-15hz", "同步"), ("asynchronous", "后台")):
        a = summary["measurements"][group + "/camera-15hz"]["first_cycle_accuracy"]["0.7"]
        if not a["samples"]:
            raise ValueError("No first-cycle accuracy samples: " + group)
        lines.append(f'| {label} | {a["samples"]} | {a["median_mm"]:.2f} | {a["p95_mm"]:.2f} | {a["max_mm"]:.2f} |')
    lines += ["", "有效预测按最多 10 Hz 抽样。用回放时间映射到原场景时刻，线性插值 armor_truth，并将 link 原点的 Y 加 1.205049455 mm 转为板面中心。同步与后台调度会产生不同的观测消费和模型发布时间，因此误差表是各自有效时段的统计；相同快照的数值一致性由单独回归测试验证。原程序没有预测轨迹字段，误差表比较的是搜索优化后的同步与后台模式。",
              "", "历史真值评估覆盖仿真回放；相机采集、总线、MAVLink、飞控和真实接触误差需在设备接入后测量。负载程序每个视觉周期执行灯条像素检测、PnP 和绿灯求交，包含生产 runner 中作为回退的额外绿灯计算。", "",
              "## 剩余计算负载", "", "以下为 180 秒后台模式。", "",
              "| 阶段 | 平均 ms | P99 ms | 最大 ms |", "|---|---:|---:|---:|"]
    for stage in ("vision_pixel", "vision_detect_pnp", "green_guide", "tof_frame", "target_tracking", "periodic_service", "periodic_learning"):
        s = sustained["stages"][stage]
        lines.append(f'| {stage} | {s["mean_ms"]:.3f} | {s["p99_ms"]:.3f} | {s["max_ms"]:.3f} |')
    lines += ["", "下一步按视觉和 ToF 的耗时设置独立调度预算，再用真实图像验证 ROI 与分支调度。控制线程采用最新输入并检查时间戳，随后复测 100 Hz 预测与 50 Hz 导航截止时间。", "",
              "## 复现与记录", "", "在仓库根目录以 PowerShell 7 执行：", "", "```powershell",
              "$ErrorActionPreference = 'Stop'", "& '.venv/Scripts/python.exe' -X utf8 'scripts/build_nano_algorithms.py'",
              "if ($LASTEXITCODE -ne 0) { throw '编译失败' }",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/run_nano_algorithm_load.py' --profile camera-15hz --periodic-async 0",
              "if ($LASTEXITCODE -ne 0) { throw '同步测试失败' }",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/run_nano_algorithm_load.py' --periodic-async 1",
              "if ($LASTEXITCODE -ne 0) { throw '后台测试失败' }", "```", "",
              f"记录目录：{args.results.relative_to(ROOT) if args.results.is_relative_to(ROOT) else args.results}。各测试保存上传哈希、命令参数、设备信息、运行输出和测量 JSON；comparison.json 保存性能和误差汇总。搜索等价性程序与原头文件快照保存在 build/nano-optimization。", ""]
    args.output.write_text("\n".join(lines), encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
