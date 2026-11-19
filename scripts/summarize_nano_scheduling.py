"""比较 Nano 视觉后台、ToF 分帧调度与周期模型验证的板端测量。"""
import argparse
import json
from pathlib import Path

from summarize_nano_optimization import ROOT, accuracy, metrics, read


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "logs/nano-scheduling/final")
    parser.add_argument("--output", type=Path, default=ROOT / "docs/nano-scheduling-20261015.md")
    args = parser.parse_args()
    baseline_dir = ROOT / "logs/nano-optimization/final/asynchronous"
    paths = {"上版/15Hz/60s": baseline_dir / "camera-15hz.json",
             "当前串行/15Hz/60s": args.results / "synchronous/camera-15hz.json",
             "后台/5Hz/60s": args.results / "pipeline/camera-5hz.json",
             "后台/15Hz/60s": args.results / "pipeline/camera-15hz.json",
             "后台/30Hz/60s": args.results / "pipeline/camera-30hz.json",
             "后台/15Hz/180s": args.results / "pipeline/sustained-15hz.json",
             "绿灯回退/15Hz/60s": args.results / "fallback/camera-15hz.json"}
    rows = {name: read(path) for name, path in paths.items()}
    manifests = [read(args.results / group / "manifest.json") for group in ("synchronous", "pipeline", "fallback")]
    manifests.append(read(baseline_dir / "manifest.json"))
    for name in ("armor.ppm", "guide.ppm", "terrain.f32", "poses.json"):
        hashes = {next(i["sha256"] for i in m["inputs"] if i["name"] == name) for m in manifests}
        if len(hashes) != 1:
            raise ValueError("Input hash mismatch: " + name)
    binaries = {next(i["sha256"] for i in m["inputs"] if i["name"] == "algorithm_load_test") for m in manifests[:3]}
    if len(binaries) != 1:
        raise ValueError("Current A/B binaries differ")
    for name, row in rows.items():
        if row["host_arch"] != "riscv64" or row["stopped_early"] or row["opencv_runtime"] != "4.9.0":
            raise ValueError("Incomplete board run: " + name)
    poses = read(args.results / "pipeline/poses.json")["poses"]
    truth_file = ROOT / "simulation/runtime/run_20261010_201647/armor_truth.jsonl"
    truth = {}
    for line in truth_file.read_text(encoding="utf-8").splitlines():
        p = json.loads(line)
        truth[p["sim_time_us"]] = p["y_m"] + .001205049455165863
    summary = {name: dict(metrics=metrics(row),
                         first_cycle_accuracy=accuracy(row, poses, truth, .7, True),
                         all_accuracy=accuracy(row, poses, truth, .7)) for name, row in rows.items()}
    (args.results / "comparison.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    before, after, sustained = rows["上版/15Hz/60s"], rows["后台/15Hz/60s"], rows["后台/15Hz/180s"]
    bm, am = metrics(before), metrics(after)
    lines = ["# Nano 视觉与 ToF 调度优化", "", "测量日期：2026-10-15。", "",
             f'15 Hz 视觉负载下，导航从 {bm["navigation_hz"]:.2f} Hz 提高至 {am["navigation_hz"]:.2f} Hz，IMU 从 {bm["imu_hz"]:.2f} Hz 提高至 {am["imu_hz"]:.2f} Hz；最长单轮从 {bm["tick_max_ms"]:.2f} ms 降至 {am["tick_max_ms"]:.2f} ms。', "",
             "## 调度与模型验证", "",
             "视觉处理在 nice=5 的独立线程执行，包含图像读取、像素检测、PnP 和绿灯回退。线程保留一个执行任务和一个最新待处理任务；结果保留曝光时间、帧序号与曝光时刻位姿。控制线程只提交请求和接收结果，未来帧和过期帧丢弃。runner 读取 PPM 时核对内嵌时间与序号，图像被更新后不会错配元数据。",
             "", "三路 ToF 各保留最新帧，按时间顺序每轮最多融合一帧。runner 在导航发布后处理深度，并保留原测量时间交给融合器检查时效。发布节拍按固定 20 ms 槽位推进，晚到时跳过积压槽位，避免逐次累计漂移。",
             "", "周期模板增加局部相位检查：与相邻模板格突变超过 max(1 m/s, 8×模板幅度/周期) 对应位移时，禁用该格及相邻格的预测。后台学习发布前检查最新最多 256 条新增观测，以残差、观测间隔和模型年龄检查候选。",
             "", "回归测试覆盖重复帧、时间/序号不匹配、未来/陈旧结果、积压替换、曝光位姿转换、PnP 成功时跳过绿灯，以及周期模板尖峰和搜索期间目标运动改变。尖峰用例在修改前可复现超出 80 mm 的有效预测；修改后保持大部分正常相位可用并拒绝异常相位。", "",
             "## 板端性能", "",
             "| 配置 | 视觉处理 Hz | 导航 Hz | IMU Hz | CPU % | 单轮 P99 ms | 单轮最大 ms | 内存峰值 MiB |",
             "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for name, row in rows.items():
        m = metrics(row)
        lines.append(f'| {name} | {m["camera_hz"]:.2f} | {m["navigation_hz"]:.2f} | {m["imu_hz"]:.2f} | {m["cpu_percent"]:.1f} | {m["tick_p99_ms"]:.2f} | {m["tick_max_ms"]:.2f} | {m["peak_mib"]:.1f} |')
    lines += ["", "上版为仅周期学习后台化的测量。当前串行与后台使用同一二进制；串行关闭视觉后台与 ToF 分帧，其余模型验证相同。主要对照每个视觉周期都执行三种视觉分支，输入文件 SHA-256 一致。绿灯回退配置仅在 PnP 失败时执行绿灯，计算量与主对照不同。",
              "", "视觉处理 Hz 按完成的 PnP 调用统计；后台中完成而尚未发布的结果也计入处理次数。导航和 IMU 为函数调用频率；实际传感器采集、链路和飞控响应不在回放范围内。", "",
              "## 帧龄、丢帧与导航间隔", "",
              "| 配置 | 已用图像 | 待处理替换 | 陈旧/未来 | 帧龄 P99 ms | 帧龄最大 ms | 导航间隔 P99 ms | 导航间隔最大 ms |",
              "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for name in ("后台/15Hz/60s", "后台/30Hz/60s", "后台/15Hz/180s", "绿灯回退/15Hz/60s"):
        row = rows[name]; vision = row["vision_pipeline"]; age = vision["frame_age"]; interval = row["navigation_intervals"]
        lines.append(f'| {name} | {vision["used"]} | {vision["pending_replaced"]} | {vision["stale"]}/{vision["future"]} | {age["p99_ms"]:.1f} | {age["max_ms"]:.1f} | {interval["p99_ms"]:.2f} | {interval["max_ms"]:.2f} |')
    q = sustained["tof_queue"]; v = sustained["vision_pipeline"]; b = sustained["periodic_background"]
    max_temp = max(t for row in rows.values() for sample in row["resources"] for t in sample.get("temperatures_c", {}).values())
    lines += ["", f'180 秒测试中，ToF 提交 {q["submitted"]} 帧、取出 {q["taken"]} 帧、替换 {q["replaced"]} 帧；视觉失败 {v["failed"]} 次，周期搜索失败 {b["failed"]} 次，发布前拒绝 {b["publication_rejected"]} 次。最高采样温度 {max_temp:.1f}°C。平均频率不代表每次导航都满足 20 ms 截止时间，尾部延迟以上表实测间隔为准。', "",
              "## 预测误差与覆盖率", "",
              "首次连续回放内，置信度 ≥0.7 的有效预测对齐历史仿真真值；最多每 100 ms 记录一次。", "",
              "| 配置 | 误差样本数 | 绝对误差中位 mm | P95 mm | 最大 mm | 全时段有效/调用 |",
              "|---|---:|---:|---:|---:|---:|"]
    for name in ("上版/15Hz/60s", "当前串行/15Hz/60s", "后台/15Hz/60s", "后台/15Hz/180s"):
        a = summary[name]["first_cycle_accuracy"]; m = metrics(rows[name])
        if not a["samples"]:
            raise ValueError("No accuracy samples: " + name)
        lines.append(f'| {name} | {a["samples"]} | {a["median_mm"]:.2f} | {a["p95_mm"]:.2f} | {a["max_mm"]:.2f} | {m["valid_predictions"]}/{m["prediction_calls"]} |')
    lines += ["", "包含循环交界处的全部有效预测如下。", "",
              "| 全部回放 | 样本数 | 绝对误差中位 mm | P95 mm | 最大 mm |", "|---|---:|---:|---:|---:|"]
    for name in ("上版/15Hz/60s", "当前串行/15Hz/60s", "后台/15Hz/60s", "后台/15Hz/180s"):
        a = summary[name]["all_accuracy"]
        lines.append(f'| {name} | {a["samples"]} | {a["median_mm"]:.2f} | {a["p95_mm"]:.2f} | {a["max_mm"]:.2f} |')
    lines += ["", "原观测每 47.092 s 循环，交界处目标相位跳变，仍可产生较大的有效预测误差；需要进一步验证运动变化检测与重学恢复时间。有效/调用覆盖整个测试窗口，包含交界处。真值线性插值并加 1.205049455 mm 的板面中心 Y 偏移。不同调度产生不同学习窗口和有效时段，误差统计不能作为实飞命中精度。", "",
              "视觉使用固定测试帧，定位与周期模型消费 2,093 条历史位置观测。测量验证队列、算法负载和时间预算；真实运动图像下的漏检、端到端帧龄及接触轨迹仍需相机序列和闭环仿真验证。", "",
              "## 验证与复现", "",
              "CMake 全量构建与 14 项 CTest 通过；关闭 OpenCV 的 runner 与像素工作线程也通过构建和测试。Nano 交叉编译使用板端 OpenCV 4.9.0 和 GCC 10.2.0。", "",
              "在仓库根目录以 PowerShell 7 执行：", "", "```powershell", "$ErrorActionPreference = 'Stop'",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/build_nano_algorithms.py'", "if ($LASTEXITCODE -ne 0) { throw '编译失败' }",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/run_nano_algorithm_load.py' --vision-async 1 --tof-bounded 1",
              "if ($LASTEXITCODE -ne 0) { throw '板端测试失败' }",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/run_nano_algorithm_load.py' --profile camera-15hz --vision-branches fallback",
              "if ($LASTEXITCODE -ne 0) { throw '回退分支测试失败' }", "```", "",
              "测量记录：logs/nano-scheduling/final，包含输入/程序/源码哈希、命令参数、设备信息、测量 JSON 和日志。上版快照与程序位于 build/nano-scheduling/before。", ""]
    args.output.write_text("\n".join(lines), encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
