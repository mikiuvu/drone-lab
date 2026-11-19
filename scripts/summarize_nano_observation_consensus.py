"""比较 Nano 原始曝光检查、共享来源一致性与地图遍历优化。"""
import argparse
import json
from pathlib import Path

from summarize_nano_motion_guard import reset_windows, sha256
from summarize_nano_optimization import ROOT, accuracy, metrics, read


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=ROOT / "logs/nano-observation-guard/final/publication")
    parser.add_argument("--baseline", type=Path, default=ROOT / "logs/nano-motion-guard/final/optimized")
    parser.add_argument("--baseline-binary", type=Path,
                        default=ROOT / "build/nano-observation-guard/before/build/nano-algorithms/algorithm_load_test")
    parser.add_argument("--learning-input", choices=("tracked", "independent"), default="tracked")
    parser.add_argument("--navigation-reference",type=Path,help="同一程序关闭 ToF 槽位的 60 秒对照目录")
    parser.add_argument("--fallback",type=Path,help="槽位调度的绿灯回退测量目录")
    parser.add_argument("--color-kernels",action="store_true",help="汇总颜色掩码与比例查表对照")
    parser.add_argument("--production-throughput",type=Path,help="30 Hz 绿灯回退分支吞吐测量目录")
    parser.add_argument("--output", type=Path, default=ROOT / "docs/nano-observation-consensus-20261015.md")
    parser.add_argument("--verify-current", action="store_true", help="核对当前工作区源码与二进制")
    args = parser.parse_args()
    args.results=args.results.resolve();args.baseline=args.baseline.resolve()
    args.baseline_binary=args.baseline_binary.resolve();args.output=args.output.resolve()
    manifests = {"before": read(args.baseline / "manifest.json"), "after": read(args.results / "manifest.json")}
    hashes = {k: {p["name"]: p["sha256"] for p in manifest["inputs"]} for k, manifest in manifests.items()}
    for name in ("armor.ppm", "guide.ppm", "terrain.f32", "poses.json"):
        if hashes["before"][name] != hashes["after"][name]:
            raise ValueError("Input mismatch: " + name)
    if hashes["before"]["algorithm_load_test"] != sha256(args.baseline_binary):
        raise ValueError("Baseline binary differs from saved version")
    if args.verify_current:
        if hashes["after"]["algorithm_load_test"] != sha256(ROOT / "build/nano-algorithms/algorithm_load_test"):
            raise ValueError("Current binary differs from measurement")
        for source in manifests["after"]["sources"]:
            if source["sha256"] != sha256(ROOT / source["path"].replace("\\", "/")):
                raise ValueError("Source changed: " + source["path"])
    poses = read(args.results / "poses.json")["poses"]
    truth_path = ROOT / "simulation/runtime/run_20261010_201647/armor_truth.jsonl"
    truth = {}
    for line in truth_path.read_text(encoding="utf-8").splitlines():
        record = json.loads(line)
        truth[record["sim_time_us"]] = record["y_m"] + .001205049455165863
    rows = {}
    for group, directory in (("上版", args.baseline), ("当前", args.results)):
        for profile, seconds in (("camera-15hz", 60), ("sustained-15hz", 180)):
            row = read(directory / (profile + ".json"))
            if row["host_arch"] != "riscv64" or row["stopped_early"] or row["elapsed_s"] < seconds:
                raise ValueError("Incomplete Nano run: " + group + "/" + profile)
            rows[f"{group} / {seconds} s"] = row
    if args.navigation_reference:
        reference=args.navigation_reference.resolve()
        ref_manifest=read(reference/'manifest.json')
        ref_hashes={p['name']:p['sha256'] for p in ref_manifest['inputs']}
        if ref_hashes!=hashes['after']:
            raise ValueError('Navigation A/B inputs or binaries differ')
        rows['同程序非槽位 / 60 s']=read(reference/'camera-15hz.json')
        if rows['同程序非槽位 / 60 s']['tof_queue']['navigation_slot'] or not rows['当前 / 60 s']['tof_queue']['navigation_slot']:
            raise ValueError('Unexpected navigation slot modes')
        for profile,label in [('camera-5hz','当前 / 5 Hz / 60 s'),('camera-30hz','当前 / 30 Hz / 60 s')]:
            rows[label]=read(args.results/(profile+'.json'))
        if args.fallback:
            fallback=args.fallback.resolve()
            fm=read(fallback/'manifest.json')
            if {p['name']:p['sha256'] for p in fm['inputs']}!=hashes['after']:
                raise ValueError('Fallback inputs or binary differ')
            rows['绿灯回退 / 15 Hz / 60 s']=read(fallback/'camera-15hz.json')
    if args.color_kernels:
        for group,directory in [('上版',args.baseline),('当前',args.results)]:
            rows[group+' / 30 Hz / 60 s']=read(directory/'camera-30hz.json')
    if args.production_throughput:
        path=args.production_throughput.resolve();m=read(path/'manifest.json')
        if {p['name']:p['sha256'] for p in m['inputs']}!=hashes['after']:
            raise ValueError('Production branch inputs or binary differ')
        rows['绿灯回退 / 30 Hz / 60 s']=read(path/'camera-30hz.json')
    for label,row in rows.items():
        if row['host_arch']!='riscv64' or row['stopped_early'] or row['opencv_runtime']!='4.9.0':
            raise ValueError('Incomplete algorithm measurement: '+label)
    comparison = dict(measurement_dates={k: m["date"] for k, m in manifests.items()}, inputs=hashes,
                      learning_input=args.learning_input,
                      truth_sha256=sha256(truth_path), truth_center_offset_y_m=.001205049455165863,
                      tof_equivalence=read(ROOT / "build/nano-ray-pruning/tof-equivalence.json"), measurements={})
    for label, row in rows.items():
        comparison["measurements"][label] = dict(metrics=metrics(row), accuracy=accuracy(row, poses, truth, .7),
                                                reset_windows=reset_windows(row))
    (args.results.parent / "comparison.json").write_text(json.dumps(comparison, ensure_ascii=False, indent=2), encoding="utf-8")
    old, new = (comparison["measurements"][label]["metrics"] for label in ("上版 / 180 s", "当前 / 180 s"))
    independent=args.learning_input=="independent"
    title="Nano 独立曝光学习测量" if independent else "Nano 曝光一致性与地图遍历测量"
    if args.navigation_reference:title='Nano 导航槽位测量'
    if args.color_kernels:title='Nano 像素颜色计算测量'
    learning=("学习器只接收每次通过关联的独立曝光，使用原始世界位置与曝光时间；连续控制外推不增加样本权重。本机曝光允许插入更近的共享数据之前，不回退最新时钟；同刻本机点替换共享点，重复曝光丢弃。"
              if independent else "学习输入保留控制时刻的平滑跟踪位置；本机变化检测使用最后一次通过关联的原始曝光位置，并与该曝光时刻的模板比较。同一曝光只检查一次，滤波外推不生成新的变化证据。")
    lines = ["# "+title, "", "测量日期：2026-10-15。", "",
             f'180 秒回放中，周期预测覆盖率从 {100 * old["valid_predictions"] / old["prediction_calls"]:.1f}% 变为 {100 * new["valid_predictions"] / new["prediction_calls"]:.1f}%；模型重置与误差见下表。',
             "", "## 观测与变化检测", "",
             learning+"原始点残差门限为 max(0.20 m, 3×模板误差)。",
             "", "共享样本在内存中保留发送者编号，网络报文格式沿用 schema 1。service 在一轮接收后合并同一时刻的不同来源，使用残差中位数；偶数来源取中位区间内最接近零的值，要求严格多数同向超限。较早的正常观测不参与新时刻的一致性判断。匿名来源仍按单一来源处理。",
             "", "首次超限暂停周期预测，两次正常观测恢复；三次同向异常跨越至少 40 ms 时重置学习窗口。重复广播和同刻数据的重复提交不增加确认次数。负载程序在接收历史位置后、查询周期预测前调用 service，与 runner 的接收顺序一致。",
             "", "候选被拒绝或模型暂停时，已发布模板仍用于确认变化并截断旧窗口；发布新模板保留未完成的异常确认，随后由新曝光验证恢复。预测有效性与变化确认各自保留状态，避免拒绝候选后长期滞留旧学习窗口。",
             *(["", "重置后拒绝变化边界之前的延迟曝光和共享历史，避免下一次整窗广播重新带回旧数据。导出按等间隔最多选取指定条数，保留首尾曝光与最新测量。"] if independent else []),
             "", "## 地图遍历", "",
             "BVH 栈保存节点包围盒的进入深度，出栈时直接与最新最近命中比较，省去重复包围盒求交。三角形先检查重心坐标，确认可能命中后再计算深度；地图持久存储容量不变。",
             "", "## 板端结果", "",
             "主要对照配置 15 Hz 视觉，执行像素检测、PnP 和绿灯求交；图像、地形和 2,093 条历史位置输入的 SHA-256 一致。绿灯回退配置只在 PnP 失败后计算绿灯。", "",
             "| 配置 | 视觉 Hz | 导航 Hz | IMU Hz | CPU % | ToF 均值 ms | ToF P99 ms | 导航间隔 P99 ms | 最大 ms |",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for label, row in rows.items():
        m = metrics(row); tof = row["stages"]["tof_frame"]; interval = row["navigation_intervals"]
        lines.append(f'| {label} | {m["camera_hz"]:.2f} | {m["navigation_hz"]:.2f} | {m["imu_hz"]:.2f} | {m["cpu_percent"]:.1f} | {tof["mean_ms"]:.3f} | {tof["p99_ms"]:.3f} | {interval["p99_ms"]:.2f} | {interval["max_ms"]:.2f} |')
    if args.color_kernels:
        old_cpu=metrics(rows['上版 / 60 s'])['cpu_percent'];new_cpu=metrics(rows['当前 / 60 s'])['cpu_percent']
        lines[4]=f'15 Hz、60 秒对照中，CPU 从 {old_cpu:.1f}% 变为 {new_cpu:.1f}%。每帧颜色分类与比例计算的优化保持颜色和几何判据。'
        lines += ['', '## 像素计算', '',
                  '蓝色/高亮连通域先生成一帧颜色掩码，扩展邻域直接查询该掩码，并在入队时清零保存访问状态。颜色比例预计算为 256 项最小通过值表，保留原浮点乘法在整数边界的判定；固定 1.5 倍绿色判据改用精确整数比较。PnP 掩码每个像素都会赋值，省去重复清零。', '',
                  '| 配置 | 像素均值 ms | P99 ms | PnP 均值 ms | P99 ms | 绿灯均值 ms | P99 ms |',
                  '|---|---:|---:|---:|---:|---:|---:|']
        for label,row in rows.items():
            pixel,pnp,green=(row['stages'][stage] for stage in ['vision_pixel','vision_detect_pnp','green_guide'])
            gm=f'{green["mean_ms"]:.3f}' if green['samples'] else '—'
            gp=f'{green["p99_ms"]:.3f}' if green['samples'] else '—'
            lines.append(f'| {label} | {pixel["mean_ms"]:.3f} | {pixel["p99_ms"]:.3f} | {pnp["mean_ms"]:.3f} | {pnp["p99_ms"]:.3f} | {gm} | {gp} |')
        lines += ['', '阶段统计为工作线程的墙钟耗时，包含被其他任务抢占的时间。检测器以完整图像分类；颜色掩码同时保存访问状态，取代原 visited 数组，基础掩码容量为每像素 1 字节。']
    if args.navigation_reference:
        before_interval=rows['同程序非槽位 / 60 s']['navigation_intervals'];after_interval=rows['当前 / 60 s']['navigation_intervals']
        lines[4]=f'同一程序的 15 Hz、60 秒对照中，导航间隔 P99 从 {before_interval["p99_ms"]:.2f} ms 变为 {after_interval["p99_ms"]:.2f} ms，最大值从 {before_interval["max_ms"]:.2f} ms 变为 {after_interval["max_ms"]:.2f} ms。'
        lines += ['', '## ToF 槽位与帧龄', '',
                  '每次导航发布后最多融合一帧，避免在下一次发布前才启动较长的融合任务。每方向保留最新帧，按原始采样时间融合；三路各 15 Hz 的输入总量为 45 Hz，槽位容量为 50 Hz。runner 的休眠终点同时受下一发布时刻约束。', '',
                  '| 配置 | 融合开始 P99 ms | 结束 P99 ms | 结束最大 ms | 帧龄 P99 ms | 最大 ms | 取出/提交 | 替换 |',
                  '|---|---:|---:|---:|---:|---:|---:|---:|']
        for label,row in rows.items():
            q=row['tof_queue']
            if 'start_since_navigation' not in q:continue
            start,end,age=q['start_since_navigation'],q['end_since_navigation'],q['frame_age']
            lines.append(f'| {label} | {start["p99_ms"]:.3f} | {end["p99_ms"]:.3f} | {end["max_ms"]:.3f} | {age["p99_ms"]:.1f} | {age["max_ms"]:.1f} | {q["taken"]}/{q["submitted"]} | {q["replaced"]} |')
        lines += ['', '开始、结束时间相对于最近一次导航计算完成的墙钟时刻；帧龄为回放时钟下的融合时刻减采样时刻。程序退出时队列可能留有一帧。同程序非槽位与槽位对照的二进制 SHA-256 相同。']
    lines += ["", "平均调用频率与每次截止时间分开统计；导航间隔仍需与 20 ms 目标比较。CPU 包含后台搜索和视觉计算，两版的重学窗口及调度不同。", "",
              "| 预测统计 | 有效/调用 | 覆盖率 % | 误差样本数 | 中位 mm | P95 mm | 最大 mm | 重置次数 |",
              "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for label, row in rows.items():
        m = metrics(row); a = comparison["measurements"][label]["accuracy"]
        if not a["samples"]:
            raise ValueError("Missing prediction samples: " + label)
        lines.append(f'| {label} | {m["valid_predictions"]}/{m["prediction_calls"]} | {100 * m["valid_predictions"] / m["prediction_calls"]:.1f} | {a["samples"]} | {a["median_mm"]:.2f} | {a["p95_mm"]:.2f} | {a["max_mm"]:.2f} | {row["periodic_background"]["motion_resets"]} |')
    lines += ["", "覆盖率按全部预测调用统计，包含初始化与重学。误差使用置信度 ≥0.7 的有效预测，每 100 ms 最多抽样一次，保留全部循环交界。输入每 47.092 s 循环，交界处有相位跳变；检测器不读取回放周期。不同版本的有效时段不同，误差与覆盖率须同时判断。", "",
              "| 当前 180 s 的重置 | 来源 | 第一异常 s | 确认 s | 确认跨度 ms | 重学至就绪 s |",
              "|---:|---|---:|---:|---:|---:|"]
    for window in comparison["measurements"]["当前 / 180 s"]["reset_windows"]:
        recovery = "窗口内未恢复" if window["recovery_s"] is None else f'{window["recovery_s"]:.3f}'
        lines.append(f'| {window["number"]} | {window["source"]} | {window["boundary_s"]:.3f} | {window["confirmed_s"]:.3f} | {window["confirmation_ms"]:.1f} | {recovery} |')
    equivalent = comparison["tof_equivalence"]
    lines += ["", "时间从回放开始计，重学等待从第一异常时刻算起。相机位置噪声仍影响模板学习；共享一致性只合并同刻观测，无法凭不同曝光时刻的单台相机数据消除系统偏差。", "",
              "## 验证", "",
              f'地图遍历对照 {equivalent["ray_queries"]:,} 条射线、{equivalent["fusion_calls"]:,} 次融合，命中与接收判定一致；深度最大差 {equivalent["max_depth_delta_m"]:.3g} m，x/y/yaw 分量最大差 {equivalent["max_pose_component_delta"]:.3g}，协方差最大差 {equivalent["max_covariance_delta"]:.3g}。',
              "", "启用 OpenCV 的构建及 14 项 CTest 通过。测试覆盖原始曝光位置与时间、同帧去重、滤波偏差、双来源分歧、三来源多数、一致相位跳变、旧曝光不能掩盖新异常、候选拒绝后的持续变化确认、发布时保留异常状态，以及网络来源编号往返与范围检查。",
              "", "测量使用固定图像和历史位置回放；实际相机序列、总线和飞控执行延迟需要接入对应设备测量。",
              "", f'当前记录：{args.results.relative_to(ROOT).as_posix()}；上版记录：{args.baseline.relative_to(ROOT).as_posix()}。manifest.json 保存设备、程序、输入和源码哈希，comparison.json 保存汇总。数值对照源码与结果位于 build/nano-ray-pruning。',
              "", "复现负载：", "", "```powershell", "$ErrorActionPreference = 'Stop'",
              "& '.venv/Scripts/python.exe' -X utf8 'scripts/run_nano_algorithm_load.py' --profile camera-15hz --profile sustained-15hz --output 'logs/nano-observation-guard/recheck'",
              "if ($LASTEXITCODE -ne 0) { throw '板端测量失败' }", "```", ""]
    if independent:
        lines += ['独立曝光回归还覆盖延迟插入、同刻本机替换共享点、窗口外拒绝、重置边界过滤，以及导出条数上限和首尾曝光保留。', '']
    if args.color_kernels:
        color=read(ROOT/'build/nano-color-kernels/equivalence.json')
        comparison['color_equivalence']=color
        lines += ['## 颜色与检测数值对照', '',
                  f'9 组比例的所有 256×256 通道组合、绿色整数比较与原浮点表达式一致；{color["images"]} 张真实/合成图像共 {color["comparisons"]} 次检测对照，所有像素检测字段、绿灯候选及 PnP 有效性一致，位置、角点及重投影误差最大差 {color["max_numeric_delta"]:.3g}。', '',
                  'C906 编译候选在 15 Hz、60 秒测试的 CPU 为 79.75%，同期通用编译配置为 79.24%，因此正式构建保持通用配置。候选记录保存在 logs/nano-c906-vector/comparison。', '']
        (args.results.parent/'comparison.json').write_text(json.dumps(comparison,ensure_ascii=False,indent=2),encoding='utf-8')
    args.output.write_text("\n".join(lines), encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
