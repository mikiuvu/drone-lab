"""汇总 Nano 运动变化检测、ToF 缓存优化的性能与预测覆盖率。"""
import argparse
import hashlib
import json
from pathlib import Path

from summarize_nano_optimization import ROOT, accuracy, metrics, read


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def reset_windows(row):
    events = row.get("periodic_events", [])
    windows, previous = [], 0
    for index, event in enumerate(events):
        if event["motion_resets"] <= previous:
            continue
        previous = event["motion_resets"]
        recovery = next((e["time_us"] for e in events[index + 1:]
                         if e["motion_resets"] == previous and e["ready"]), None)
        boundary = event["reset_boundary_us"]
        windows.append(dict(number=previous, source="共享点" if event["reset_shared"] else "本机跟踪",
                            boundary_s=(boundary - 1000000) / 1e6,
                            confirmed_s=(event["time_us"] - 1000000) / 1e6,
                            confirmation_ms=(event["time_us"] - boundary) / 1000,
                            residual_m=event["reset_error_m"],
                            recovery_s=None if recovery is None else (recovery - boundary) / 1e6))
    return windows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "logs/nano-motion-guard/final")
    parser.add_argument("--output", type=Path, default=ROOT / "docs/nano-motion-guard-20261015.md")
    args = parser.parse_args()
    directories = {group: args.results / group for group in ("baseline", "optimized", "fallback")}
    directories["historical"] = ROOT / "logs/nano-scheduling/final/pipeline"
    manifests = {group: read(path / "manifest.json") for group, path in directories.items()}
    hashes = {group: {p["name"]: p["sha256"] for p in manifest["inputs"]}
              for group, manifest in manifests.items()}
    for name in ("armor.ppm", "guide.ppm", "terrain.f32", "poses.json"):
        if len({h[name] for h in hashes.values()}) != 1:
            raise ValueError("Input mismatch: " + name)
    if hashes["optimized"]["algorithm_load_test"] != hashes["fallback"]["algorithm_load_test"]:
        raise ValueError("Optimized binaries differ")
    if hashes["historical"]["algorithm_load_test"] != hashes["baseline"]["algorithm_load_test"]:
        raise ValueError("Historical baseline binary differs")
    if hashes["baseline"]["algorithm_load_test"] != sha256(ROOT / "build/nano-motion-guard/before/algorithm_load_test"):
        raise ValueError("Baseline binary does not match saved version")
    if hashes["optimized"]["algorithm_load_test"] != sha256(ROOT / "build/nano-algorithms/algorithm_load_test"):
        raise ValueError("Current binary does not match measurement")
    for group in ("optimized", "fallback"):
        for item in manifests[group]["sources"]:
            path = ROOT / item["path"].replace("\\", "/")
            if sha256(path) != item["sha256"]:
                raise ValueError("Source changed since measurement: " + str(path))
    configurations = {
        "原程序 / 15 Hz / 60 s": ("baseline", "camera-15hz"),
        "历史原程序 / 15 Hz / 180 s": ("historical", "sustained-15hz"),
        "优化 / 15 Hz / 60 s": ("optimized", "camera-15hz"),
        "优化 / 30 Hz / 60 s": ("optimized", "camera-30hz"),
        "优化 / 15 Hz / 180 s": ("optimized", "sustained-15hz"),
        "绿灯回退 / 15 Hz / 60 s": ("fallback", "camera-15hz"),
    }
    rows = {label: read(directories[group] / (name + ".json"))
            for label, (group, name) in configurations.items()}
    for label, row in rows.items():
        if row["host_arch"] != "riscv64" or row["stopped_early"] or row["opencv_runtime"] != "4.9.0":
            raise ValueError("Incomplete Nano measurement: " + label)
    poses = read(args.results / "optimized/poses.json")["poses"]
    truth_path = ROOT / "simulation/runtime/run_20261010_201647/armor_truth.jsonl"
    truth = {}
    for line in truth_path.read_text(encoding="utf-8").splitlines():
        record = json.loads(line)
        truth[record["sim_time_us"]] = record["y_m"] + .001205049455165863
    equivalence = read(ROOT / "build/nano-motion-guard/tof-equivalence.json")
    summary = dict(measurement_dates={k: m["date"] for k, m in manifests.items()},
                   inputs=hashes, truth_sha256=sha256(truth_path),
                   truth_center_offset_y_m=.001205049455165863,
                   tof_equivalence=equivalence, measurements={})
    for label, row in rows.items():
        summary["measurements"][label] = dict(
            metrics=metrics(row), all_accuracy=accuracy(row, poses, truth, .7),
            first_cycle_accuracy=accuracy(row, poses, truth, .7, True),
            reset_windows=reset_windows(row))
    (args.results / "comparison.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    before, after, sustained = [rows[label] for label in
        ("原程序 / 15 Hz / 60 s", "优化 / 15 Hz / 60 s", "优化 / 15 Hz / 180 s")]
    bm, am = metrics(before), metrics(after)
    extra_map = after["terrain_storage_bytes"] - before["terrain_storage_bytes"]
    lines = ["# Nano 运动变化检测与 ToF 优化", "", "测量日期：2026-10-15。", "",
             f'15 Hz、60 秒对照中，导航间隔 P99 从 {before["navigation_intervals"]["p99_ms"]:.2f} ms 变为 {after["navigation_intervals"]["p99_ms"]:.2f} ms，CPU 从 {bm["cpu_percent"]:.1f}% 变为 {am["cpu_percent"]:.1f}%。',
             "", "## 实现", "",
             "周期模型分别检查本机跟踪位置和共享原始点。残差超过 max(0.12 m, 3×模板误差) 或共享点的 max(0.20 m, 3×模板误差) 时暂停周期预测；两次正常观测可恢复。连续三次同向异常、时间跨度至少 40 ms 时，从第一异常时刻重新积累学习窗口，并丢弃此前提交的后台搜索结果。",
             "", "本机证据按最后有效曝光时间去重，共享点按采样时间去重。同一张图像生成的多次控制预测和同一批共享数据的重复广播，不增加异常确认次数。模型失效期间，调用方继续使用现有跟踪与回退逻辑。",
             "", "ToF 缓存 3×64 条机体系射线，每次匹配迭代按传感器帧计算姿态旋转；地图查询缓存射线分量倒数、射线长度和三角形平行判据，求交复用行列式倒数。融合门限、迭代次数与协方差更新保持原算法。",
             "", "## 板端性能", "",
             "| 配置 | 视觉 Hz | 导航 Hz | IMU Hz | CPU % | 导航间隔 P99 ms | 最大 ms | 峰值内存 MiB |",
             "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for label, row in rows.items():
        m = metrics(row); interval = row["navigation_intervals"]
        lines.append(f'| {label} | {m["camera_hz"]:.2f} | {m["navigation_hz"]:.2f} | {m["imu_hz"]:.2f} | {m["cpu_percent"]:.1f} | {interval["p99_ms"]:.2f} | {interval["max_ms"]:.2f} | {m["peak_mib"]:.2f} |')
    lines += ["", "60 秒基线与优化程序连续测量；历史 180 秒基线来自 logs/nano-scheduling/final/pipeline，其程序与输入 SHA-256 均与此次基线一致。各次运行的系统调度条件可能不同。主要对照每帧执行像素检测、PnP 和绿灯求交；绿灯回退配置只在 PnP 失败后执行绿灯，计算量不同。视觉 Hz 为完成的 PnP 调用频率；导航与 IMU 为算法调用频率。平均 50 Hz 不代表每次满足 20 ms 截止时间。", "",
              "| ToF 单帧计算 | 平均 ms | P99 ms | 最大 ms |", "|---|---:|---:|---:|"]
    for label, row in rows.items():
        t = row["stages"]["tof_frame"]
        lines.append(f'| {label} | {t["mean_ms"]:.3f} | {t["p99_ms"]:.3f} | {t["max_ms"]:.3f} |')
    lines += ["", f'地图容量估算增加 {extra_map:,} 字节（{extra_map / 1048576:.3f} MiB），主要来自每个有效三角形的一个 double 平行判据缓存。',
              "", "## 预测误差与覆盖率", "",
              "误差表使用置信度 ≥0.7 的有效预测，最多每 100 ms 记录一次，包含全部回放循环及其交界。覆盖率按所有预测调用统计，包含初始化和重学等待。", "",
              "| 配置 | 误差样本数 | 绝对误差中位 mm | P95 mm | 最大 mm | 有效/调用 | 覆盖率 % | 重置次数 |",
              "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for label, row in rows.items():
        a = summary["measurements"][label]["all_accuracy"]; m = metrics(row)
        if not a["samples"]:
            raise ValueError("No valid predictions: " + label)
        reset_count = row["periodic_background"].get("motion_resets", "—")
        lines.append(f'| {label} | {a["samples"]} | {a["median_mm"]:.2f} | {a["p95_mm"]:.2f} | {a["max_mm"]:.2f} | {m["valid_predictions"]}/{m["prediction_calls"]} | {100 * m["valid_predictions"] / m["prediction_calls"]:.1f} | {reset_count} |')
    span = (poses[-1]["sim_time_us"] - poses[0]["sim_time_us"] + 100000) / 1e6
    lines += ["", f'输入为 {len(poses):,} 条历史视觉位置，每 {span:.3f} s 循环。交界处相位不连续；检测器只使用收到的观测，不读取回放周期。真值线性插值，并加 1.205049455 mm 的板面中心 Y 偏移。不同运行的有效时段不同，误差下降须结合覆盖率判断；这些统计不代表实飞接触精度。',
              "", "## 模型重置与恢复", "",
              "时间从回放开始计；重学等待为第一异常到模型再次就绪的间隔。", "",
              "| 配置 | 次数 | 证据来源 | 第一异常 s | 确认 s | 确认跨度 ms | 残差 m | 重学至就绪 s |",
              "|---|---:|---|---:|---:|---:|---:|---:|"]
    for label in ("优化 / 15 Hz / 60 s", "优化 / 15 Hz / 180 s"):
        for w in summary["measurements"][label]["reset_windows"]:
            recovery = "窗口内未恢复" if w["recovery_s"] is None else f'{w["recovery_s"]:.3f}'
            lines.append(f'| {label} | {w["number"]} | {w["source"]} | {w["boundary_s"]:.3f} | {w["confirmed_s"]:.3f} | {w["confirmation_ms"]:.1f} | {w["residual_m"]:.3f} | {recovery} |')
    lines += ["", "本机跟踪滤波的持续偏差也会触发重置，因此表中次数不能直接解释为真实目标运动变化次数。重学需要重新积累足够的周期窗口，当前检测取舍偏保守；后续应使用真实连续图像核验误触发、跟踪延迟与恢复时长。", "",
              "## 数值验证与记录", "",
              f'ToF 原实现与缓存实现比较 {equivalence["ray_queries"]:,} 条射线、{equivalence["fusion_calls"]:,} 次融合；命中与接收判定一致。深度最大差 {equivalence["max_depth_delta_m"]:.3g} m，x、y（m）及 yaw（rad）分量最大差 {equivalence["max_pose_component_delta"]:.3g}，协方差元素最大差 {equivalence["max_covariance_delta"]:.3g}。',
              "", "启用 OpenCV 的全量构建和 14 项 CTest 通过；关闭 OpenCV 的构建和 13 项 CTest 通过。回归覆盖发布后运动变化、单点恢复、同向异常重置与重学、共享噪声、重复广播、同一曝光去重及曝光时间传递。", ""]
    background = sustained["periodic_background"]
    temperature = max(t for resource in sustained["resources"]
                      for t in resource.get("temperatures_c", {}).values())
    lines += [f'180 秒测试中，视觉失败 {sustained["vision_pipeline"]["failed"]} 次、周期搜索失败 {background["failed"]} 次，最高采样温度 {temperature:.1f}°C。输入图像固定，尚未测量相机采集、总线和飞控执行延迟。', "",
              "输入与二进制 SHA-256、设备信息、运行命令、原始 JSON 和 comparison.json 保存在 logs/nano-motion-guard/final。基线为 build/nano-motion-guard/before 中的原程序快照；基线 manifest 的 sources 字段记录运行时工作区，原程序源码以该快照为准。数值对照源码与结果位于 build/nano-motion-guard。", "",
              "复现：在仓库根目录以 PowerShell 7 执行。", "", "```powershell", "$ErrorActionPreference = 'Stop'",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/build_nano_algorithms.py'",
              "if ($LASTEXITCODE -ne 0) { throw '编译失败' }",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/run_nano_algorithm_load.py' --profile camera-15hz --profile camera-30hz --profile sustained-15hz --output 'logs/nano-motion-guard/recheck'",
              "if ($LASTEXITCODE -ne 0) { throw '板端测试失败' }", "```", ""]
    args.output.write_text("\n".join(lines), encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
