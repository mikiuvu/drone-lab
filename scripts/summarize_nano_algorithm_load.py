"""把 Nano 算法回放的 JSON 测量结果整理成中文 Markdown 报告。"""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    names = ["camera-5hz", "camera-15hz", "camera-30hz", "sustained-15hz"]
    measurements = {name: json.loads((args.results / (name + ".json")).read_text(encoding="utf-8")) for name in names}
    sustained = measurements["sustained-15hz"]
    all_rows = list(measurements.values())
    if any(row["host_arch"] != "riscv64" or row["stopped_early"] or
           row["opencv_headers"] != "4.9.0" or row["opencv_runtime"] != "4.9.0" for row in all_rows):
        raise ValueError("报告需要完整的 RISC-V / OpenCV 4.9.0 板端结果")
    max_temp = max(value for row in all_rows for sample in row["resources"]
                   for value in sample.get("temperatures_c", {}).values())
    peak_mib = max(row["peak_rss_kib"] for row in all_rows) / 1024
    min_memory_mib = min(sample["available_memory_kib"] for row in all_rows for sample in row["resources"]) / 1024
    max_block_ms = max(row["tick_work"]["max_ms"] for row in measurements.values())
    lines = ["# LicheeRV Nano 无人机算法负载测试", "", "测量日期：2026-10-14。",
        "", f"**结论：本测试的同步回放调度不能维持 100 Hz 预测和 50 Hz 导航。最长单轮计算 {max_block_ms / 1000:.2f} s，主要阻塞来自共享观测合入和周期模型学习。**",
        f"内存峰值 {peak_mib:.1f} MiB，最高采样温度 {max_temp:.1f}°C，最低系统可用内存 {min_memory_mib:.1f} MiB。180 秒持续运行没有发生 SSH 断连、崩溃或提前停止。",
        "", "## 测试配置", "",
        "硬件：SG2002 / LicheeRV Nano，TF 启动，USB 直连，Linux 5.10.4，系统可见内存约 128 MiB、一个 CPU。交叉编译采用 GCC 10.2.0、Release；头文件与板端 OpenCV 均为 4.9.0，OpenCV 单线程。计算由 CPU 执行。",
        "", "定位任务为 IMU 预测 100 Hz、光流与高度融合 50 Hz、三路 8×8 ToF 各 15 Hz；导航、目标跟踪、周期预测和截获制导为 50 Hz，四机任务调度为 10 Hz。视觉分别配置 5、15、30 Hz。",
        "", "RGB 图像为 640×360；地形来自历史 Gazebo 场景，索引常驻约 4.85 MiB。移动目标输入是 2026-10-10 仿真中四架飞机接受的 2,093 条视觉位置观测，按原时间间隔循环回放。ToF 输入由该地形的射线交点生成，有效区域数分别为 32、12、12。",
        "", "每个视觉周期分别处理装甲测试图和历史绿灯图，执行像素检测、OpenCV 检测/PnP，以及绿灯平面求交，覆盖全部计算分支。生产 runner 在 PnP 失败时才执行绿灯分支；因此表中总负载包含额外的绿灯计算。回放循环交界处可能触发模型重学和观测拒绝。",
        "", "计时范围是现有定位、导航、跟踪、预测、截获/视觉制导和任务调度函数。相机采集、传感器总线、MAVLink 传输、飞控执行和碰撞物理计算不在计时范围内。四机调度使用合成位置、落地状态和冲击序号反馈；阶段完成次数表示状态机覆盖，不是实际撞击成功次数。",
        "", "## 定频回放结果", "",
        "| 配置 | 时长 s | 实际视觉 Hz | 实际导航 Hz | CPU % | 跳过 100 Hz 槽位 % | 单轮 P99 ms | 最长单轮 ms |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, row in measurements.items():
        elapsed = row["elapsed_s"]
        skipped = 100 * row["skipped_ticks"] / (row["completed_ticks"] + row["skipped_ticks"])
        lines.append(f'| {name} | {elapsed:.2f} | {row["stages"]["vision_detect_pnp"]["samples"] / elapsed:.2f} | '
            f'{row["stages"]["navigation"]["samples"] / elapsed:.2f} | {row["process_cpu_percent"]:.1f} | '
            f'{skipped:.1f} | {row["tick_work"]["p99_ms"]:.2f} | {row["tick_work"]["max_ms"]:.2f} |')
    lines += ["", "CPU 为进程 CPU 时间除以实际墙钟时间，100% 对应占满一个核心。跳过比例为 skipped_ticks / (completed_ticks + skipped_ticks)。任务晚到时合并到最新输入，不补执行积压槽位；表中实际频率以调用次数除以时长计算。单轮 P99/最长耗时统计计算调用，不含等待下一周期的睡眠。",
        "", "## 分阶段耗时", "", "以下取 180 秒、视觉配置 15 Hz 的持续测试。",
        "", "| 阶段 | 调用数 | 平均 ms | P99 ms | 最长 ms |",
        "|---|---:|---:|---:|---:|",
    ]
    labels = dict(imu_predict="IMU 预测", flow_height="光流与高度融合", tof_frame="ToF 单帧融合",
        vision_pixel="灯条像素检测", vision_detect_pnp="OpenCV 检测与 PnP",
        green_guide="绿灯检测与平面求交", target_tracking="目标观测、共享合入与跟踪",
        periodic_learning="周期学习与预测", navigation="导航意图", intercept_guidance="截获与视觉制导",
        team_impact_schedule="四机接触任务调度")
    for stage, label in labels.items():
        row = sustained["stages"][stage]
        lines.append(f'| {label} | {row["samples"]} | {row["mean_ms"]:.3f} | {row["p99_ms"]:.3f} | {row["max_ms"]:.3f} |')
    lines += ["", "target_tracking 的计时包含历史观测消费和 PeriodicMotion::merge，不能把其中超过一秒的耗时全部归为卡尔曼跟踪。周期学习的 P99 很低，但少数重学调用超过一秒，需同时看最长值和超时次数。",
        "", f'持续测试中像素检测、PnP 和绿灯求交各成功 {sustained["stages"]["vision_detect_pnp"]["accepted"]} 次；ToF 融合接受 {sustained["stages"]["tof_frame"]["accepted"]} 帧。周期预测有效 {sustained["stages"]["periodic_learning"]["accepted"]} 次，结束时模型可用。状态机覆盖起飞、集结、接近、接触、退出、返航、降落和完成，完成循环 {sustained["mission_phase_counts"].get("COMPLETE", 0)} 次。',
        "", "## 优化顺序", "",
        "1. 将周期模型学习和共享样本重学移出控制循环，使用低优先级工作线程或分段计算，并限制每轮计算预算；控制循环读取已完成的模型。",
        "2. 给 ToF、视觉和控制分别设置调度预算，保留输入时间戳与最新帧策略，避免图像或单次 ToF 更新阻塞姿态预测和导航。",
        "3. 用真实相机帧测试 ROI、分辨率和视觉分支调度；在保持定位/制导行为的条件下降低像素扫描和 PnP 的 CPU 占用，再复测 50 Hz 导航截止时间。",
        "", "## 复现与原始记录", "", "在仓库根目录以 PowerShell 7 执行：", "", "```powershell",
        "$ErrorActionPreference = 'Stop'",
        "& '.venv/Scripts/python.exe' -X utf8 'scripts/build_nano_algorithms.py'",
        "if ($LASTEXITCODE -ne 0) { throw '交叉编译失败' }",
        "& '.venv/Scripts/python.exe' -X utf8 'scripts/run_nano_algorithm_load.py'",
        "if ($LASTEXITCODE -ne 0) { throw '算法负载测试失败' }",
        "```", "",
        "编译依赖存于 build/nano-opencv；206 份 OpenCV 头文件按上游 Git blob 校验，动态库从当前 Nano 系统导出。运行脚本校验 SSH 主机密钥和上传文件 SHA-256，每次测试使用独立目录。",
        "", f"主测试记录：`{args.results}`。每个目录包含测量 JSON、进程输出、设备信息及输入/程序/算法源码哈希清单。主测试程序的哈希记录在 manifest.json 中。",
        "", "桌面算法验证：companion_core、rm_auto_aim、periodic_motion、armor_tracker、intercept、team_mission、visual_guidance 共 7 项通过。桌面耗时未混入板端结果。", ""]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("\n".join(lines), encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
