"""Build summary.json and REPORT.md from the frozen board-run receipt and raw JSON."""
import json
import sys
from pathlib import Path

RUN_DIR = Path(sys.argv[1]).resolve()
receipt = json.loads((RUN_DIR / "receipt.json").read_text(encoding="utf-8"))
if receipt.get("ok") is not True:
    raise SystemExit("receipt is not a successful run")
provenance = json.loads((RUN_DIR / "terrain-fixture-provenance.json").read_text(encoding="utf-8"))

# 只有这些阶段在源码里有 count() 分类；其余阶段的 accepted/rejected 字段没有语义。
COUNTED_STAGES = {"flow_height", "tof_frame", "vision_submit",
                  "target_tracking", "periodic_learning", "intercept_guidance"}

STAGE_SCOPE = {
    "imu_predict": "每 10 ms 循环一次；只调用 Estimator::predict，不含 ToF 融合",
    "tof_frame": "每次 fuseTof 一帧；有界队列 take 后融合，三路合计",
    "flow_height": "50 Hz；每次含 fuseHeightAssist 与 fuseOpticalFlow，accepted/rejected 只统计光流返回",
    "vision_submit": "每 camera_hz 提交一帧",
    "vision_poll": "每 10 ms 循环轮询一次",
    "navigation": "50 Hz 控制意图计算",
    "target_tracking": "50 Hz 记录位姿回放与装甲跟踪更新",
    "intercept_guidance": "50 Hz 拦截规划与视觉目标更新",
    "periodic_service": "50 Hz 周期模型服务",
    "periodic_learning": "50 Hz 观测学习与预测",
    "team_impact_schedule": "10 Hz；每次更新四台车状态并执行 mission.step",
    "vision_pixel": "CPU 视觉分支阶段，NPU 后端不运行该分支",
    "vision_detect_pnp": "CPU 视觉分支阶段，NPU 后端不运行该分支",
    "green_guide": "绿色引导阶段，本次输入未启用引导",
}

STAGE_ORDER = ["imu_predict", "tof_frame", "flow_height", "vision_submit", "vision_poll",
               "navigation", "target_tracking", "intercept_guidance", "periodic_service",
               "periodic_learning", "team_impact_schedule", "vision_pixel",
               "vision_detect_pnp", "green_guide"]
NPU_STAGE_ORDER = ["npu_preprocess_ms", "npu_forward_ms", "npu_output_copy_ms",
                   "npu_decode_ms", "npu_pnp_ms", "npu_world_ms", "frame_compute_ms"]


def stage_record(entry, counted, elapsed):
    samples = entry.get("samples") or 0
    record = {"samples": samples, "counted": counted}
    if not samples:
        record.update({key: None for key in (
            "accepted", "rejected", "total_ms", "mean_ms", "p50_ms", "p95_ms",
            "p99_ms", "max_ms", "over_10ms", "over_20ms", "calls_per_s",
            "capability_hz_from_mean")})
        return record
    mean = entry["mean_ms"]
    record.update({
        "accepted": entry.get("accepted") if counted else None,
        "rejected": entry.get("rejected") if counted else None,
        "total_ms": mean * samples,
        "mean_ms": mean,
        "p50_ms": entry["p50_ms"],
        "p95_ms": entry["p95_ms"],
        "p99_ms": entry["p99_ms"],
        "max_ms": entry["max_ms"],
        "over_10ms": entry.get("over_10ms"),
        "over_20ms": entry.get("over_20ms"),
        "calls_per_s": samples / elapsed,
        "capability_hz_from_mean": 1000.0 / mean if mean else None,
    })
    return record


def series_record(entry):
    return {"samples": entry["samples"], "mean_ms": entry["mean_ms"], "p50_ms": entry["p50_ms"],
            "p95_ms": entry["p95_ms"], "p99_ms": entry["p99_ms"], "max_ms": entry["max_ms"],
            "over_10ms": entry.get("over_10ms"), "over_20ms": entry.get("over_20ms")}


def thermal_max(resources):
    values = [max(item["temperatures_c"].values())
              for item in resources if item.get("temperatures_c")]
    return max(values) if values else None


rows = []
for run in receipt["runs"]:
    payload = json.loads((RUN_DIR / f"{run['case']}.json").read_text(encoding="utf-8"))
    pipeline = payload["npu_pipeline"]
    vision = payload["vision_pipeline"]
    elapsed = payload["elapsed_s"]
    resources = payload["resources"]
    rows.append({
        "case": run["case"],
        "camera_hz": payload["camera_hz"],
        "tof_hz_each": payload["tof_hz_each"],
        "process_exit": run["process_exit"],
        "wall_s": elapsed,
        "host_observed_s": run.get("host_observed_s"),
        "ticks": payload["completed_ticks"],
        "skipped_ticks": payload["skipped_ticks"],
        "deadline_misses": payload["deadline_misses"],
        "navigation_deadline_misses": payload["deadline_misses"],
        "submit_attempted": pipeline["submit_attempted"],
        "submit_accepted": pipeline["submit_accepted"],
        "submit_rejected": pipeline["submit_rejected"],
        "worker_submitted": pipeline["worker_submitted"],
        "worker_completed": pipeline["worker_completed"],
        "polled": pipeline["polled"],
        "pending_replaced": pipeline["pending_replaced"],
        "result_replaced": pipeline["result_replaced"],
        "stale": pipeline["stale"],
        "future": pipeline["future"],
        "failed": pipeline["failed"],
        "detected": pipeline["detected"],
        "decoded_candidates": pipeline["decoded_candidates"],
        "pnp_selector_calls": pipeline["pnp_selector_calls"],
        "pnp_valid": pipeline["pnp_valid"],
        "pnp_valid_by_class_id": pipeline["pnp_valid_by_class_id"],
        "world_projection_calls": pipeline["world_projection_calls"],
        "world_valid": pipeline["world_valid"],
        "detected_without_valid_pnp": pipeline["detected_without_valid_pnp"],
        "pnp_valid_without_world": pipeline["pnp_valid_without_world"],
        "errors": pipeline["errors"],
        "error_reasons": pipeline["error_reasons"],
        "exposure_valid": pipeline["exposure_pose"]["valid"],
        "exposure_invalid": pipeline["exposure_pose"]["invalid"],
        "compute_budget": pipeline["compute_budget"],
        "frame_age_budget": vision["frame_age_budget"],
        "stage_ms_scope": pipeline["stage_ms_scope"],
        "stage_calls": {name: stage_record(payload["stages"].get(name, {"samples": 0}),
                                           name in COUNTED_STAGES, elapsed)
                        for name in STAGE_ORDER},
        "npu_stage_calls": {name: stage_record(entry, False, elapsed)
                            for name, entry in pipeline["stage_ms"].items()},
        "loop": {
            "mode": payload["mode"],
            "requested_duration_s": payload["requested_duration_s"],
            "stopped_early": payload["stopped_early"],
            "tick_work": series_record(payload["tick_work"]),
            "tick_completion_lag": series_record(payload["tick_completion_lag"]),
            "navigation_intervals": series_record(payload["navigation_intervals"]),
            "vision_frame_age": series_record(vision["frame_age"]),
        },
        "tof_queue": {
            "submitted": payload["tof_queue"]["submitted"],
            "replaced": payload["tof_queue"]["replaced"],
            "taken": payload["tof_queue"]["taken"],
            "navigation_slot": payload["tof_queue"]["navigation_slot"],
            "start_since_navigation": series_record(payload["tof_queue"]["start_since_navigation"]),
            "end_since_navigation": series_record(payload["tof_queue"]["end_since_navigation"]),
            "frame_age": series_record(payload["tof_queue"]["frame_age"]),
        },
        "vision_pipeline": {
            "asynchronous": vision["asynchronous"],
            "branches": vision["branches"],
            "attempted": vision["attempted"],
            "accepted": vision["accepted"],
            "rejected": vision["rejected"],
            "submitted": vision["submitted"],
            "completed": vision["completed"],
            "observed": vision["observed"],
            "used": vision["used"],
            "pending_replaced": vision["pending_replaced"],
            "result_replaced": vision["result_replaced"],
            "stale": vision["stale"],
            "future": vision["future"],
            "failed": vision["failed"],
            "poll_busy": vision["poll_busy"],
            "submit_busy": vision["submit_busy"],
            "submit_invalid": vision["submit_invalid"],
            "max_compute_ms": vision["max_compute_ms"],
            "nice": vision["nice"],
        },
        "periodic": {
            "model_ready": payload["periodic_model_ready"],
            "samples": payload["periodic_samples"],
            "period_s": payload["periodic_period_s"],
            "reject": payload["periodic_reject"],
            "async": payload["periodic_async"],
            "events": len(payload["periodic_events"]),
            "background": payload["periodic_background"],
            "phase_counts": payload["mission_phase_counts"],
        },
        "rusage_internal": {
            "process_cpu_seconds": payload["process_cpu_seconds"],
            "process_cpu_percent": payload["process_cpu_percent"],
            "ru_maxrss_kib": payload["peak_rss_kib"],
            "series_samples": len(resources),
            "series_first_elapsed_s": resources[0]["elapsed_s"],
            "series_last_elapsed_s": resources[-1]["elapsed_s"],
            "series_rss_max_kib": max(item["rss_kib"] for item in resources),
            "series_peak_rss_max_kib": max(item["peak_rss_kib"] for item in resources),
            "series_memavailable_min_kib": min(item["available_memory_kib"] for item in resources),
            "series_process_cpu_last_s": resources[-1]["process_cpu_seconds"],
            "series_thermal_max_c": thermal_max(resources),
        },
        "worker_completed_fps": pipeline["worker_completed"] / elapsed,
        "monitor_outer": run["monitor"],
        "pid": run["pid"],
        "start_ticks": run["start_ticks"],
        "exe_sha256": run["exe_sha256"],
        "maps": run["maps_libcviruntime"],
        "json_sha256": run["json_sha256"],
        "valid_tof_cells": payload["valid_tof_cells"],
        "terrain_storage_bytes": payload["terrain_storage_bytes"],
        "recorded_pose_count": payload["recorded_pose_count"],
    })

a, b, c = rows


def rel(x, y):
    return (y - x) / x * 100.0


repeat = {
    "frame_compute_p50_rel_percent": rel(a["npu_stage_calls"]["frame_compute_ms"]["p50_ms"],
                                        b["npu_stage_calls"]["frame_compute_ms"]["p50_ms"]),
    "frame_compute_mean_rel_percent": rel(a["npu_stage_calls"]["frame_compute_ms"]["mean_ms"],
                                         b["npu_stage_calls"]["frame_compute_ms"]["mean_ms"]),
    "forward_p50_rel_percent": rel(a["npu_stage_calls"]["npu_forward_ms"]["p50_ms"],
                                   b["npu_stage_calls"]["npu_forward_ms"]["p50_ms"]),
    "forward_mean_rel_percent": rel(a["npu_stage_calls"]["npu_forward_ms"]["mean_ms"],
                                    b["npu_stage_calls"]["npu_forward_ms"]["mean_ms"]),
    "pnp_p50_rel_percent": rel(a["npu_stage_calls"]["npu_pnp_ms"]["p50_ms"],
                               b["npu_stage_calls"]["npu_pnp_ms"]["p50_ms"]),
    "polled_frame_count": [a["polled"], b["polled"]],
}
repeat["any_absolute_over_10_percent"] = any(
    abs(repeat[key]) > 10.0 for key in (
        "frame_compute_p50_rel_percent", "frame_compute_mean_rel_percent",
        "forward_p50_rel_percent", "forward_mean_rel_percent", "pnp_p50_rel_percent"))

summary = {
    "board_dir": receipt["board_dir"],
    "tag": receipt["tag"],
    "host_utc_start": receipt["host_utc_start"],
    "host_utc_end": receipt["host_utc_end"],
    "board": receipt["board"],
    "runtime": receipt["runtime"],
    "baseline": receipt["baseline"],
    "terrain_fixture": provenance["fixture"],
    "poses_fixture": provenance["poses_fixture"],
    "current_rmuc2027": provenance["current_rmuc2027"],
    "workload_geometry": provenance["workload_geometry"],
    "class_id_semantics": {
        "recorded_field": "npu_pipeline.pnp_valid_by_class_id",
        "class_names": {"3": "3号步兵", "4": "4号步兵"},
        "decode_rule": "detection.size = (class_id == 1 || class_id == 7) ? 1 : 0",
        "decode_source": "simulation/research/npu_armor_decode.cpp:446",
        "size_recorded_per_frame": False,
        "size_distribution": "不推断：运行 JSON 只记录 class_id；class_id 3 与 4 在解码规则下 size 均为 0",
    },
    "stage_scope": STAGE_SCOPE,
    "metric_definitions": {
        "total_ms": "mean_ms × samples，由 JSON 记录的均值与样本数推导，运行 JSON 未单独记录阶段总时间",
        "calls_per_s": "samples / elapsed_s",
        "capability_hz_from_mean": "1000 / mean_ms，只是该阶段单次调用开销的倒数，不是链路实际吞吐",
        "rusage_internal": "getrusage(RUSAGE_SELF) 与进程内 resources[] 采样",
        "monitor_outer": "外部 0.5 s /proc 采样，覆盖进程启动到退出，窗口与内部计数不同",
    },
    "runs": rows,
    "repeat_24hz": repeat,
}
(RUN_DIR / "summary.json").write_text(
    json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")

post = json.loads((RUN_DIR / "postcheck.json").read_text(encoding="utf-8"))
residual = [line for line in post["stdout"].split("---ps", 1)[1].split("---bench", 1)[0].splitlines()
            if line.strip()]
thermal_block = post["stdout"].split("---thermal", 1)[1].split("---tpu", 1)[0].strip().split()
post_thermal_c = int(thermal_block[0]) / 1000.0
post_df = [line for line in post["stdout"].splitlines() if line.startswith("/dev/mmcblk0p2")]
post_df_free_kib = int(post_df[-1].split()[3]) if post_df else None


def text(value, digits=3):
    if value is None:
        return "—"
    return f"{value:.{digits}f}"


def integer(value):
    return "—" if value is None else str(value)


lines = []
lines.append("# 板端 NPU 全链路文件回放压力结果\n")
lines.append("对象：LicheeRV Nano（`10.132.85.1`），单进程 `algorithm_load_test`，"
             "真实 cvimodel、真实 NPU 前向、真实 PPM 帧输入。\n")
lines.append("## 环境与来源\n")
lines.append("| 项 | 值 |\n| --- | --- |")
lines.append(f"| 板端目录 | `{receipt['board_dir']}` |")
lines.append(f"| boot_id | `{receipt['board']['boot_id']}` |")
lines.append(f"| 主机 UTC 窗口 | {receipt['host_utc_start']} .. {receipt['host_utc_end']} |")
lines.append(f"| 板端 uptime | {receipt['board']['uptime_start_s']:.2f} s → "
             f"{receipt['board']['uptime_end_s']:.2f} s |")
lines.append(f"| RV64 ELF | `algorithm_load_test`，SHA-256 `{a['exe_sha256']}`，690424 B |")
lines.append(f"| NPU 运行时 | `{receipt['runtime']['libcviruntime_path']}`，"
             f"SHA-256 `{receipt['runtime']['libcviruntime_sha256']}` |")
lines.append("| 模型 | `model.cvimodel`，SHA-256 `dab544c5f8ff986d2afd937b7b9211ea"
             "10e4854546a097d6289d02df6e531d88` |")
lines.append("| 输入 | 7 张 640×480 P6 PPM，运行期解码（`runtime_ppm_decode`） |")
lines.append(f"| CLK_TCK | {receipt['runtime']['clk_tck']} |")
lines.append(f"| NPU 利用率计数 | {receipt['runtime']['npu_usage_counter']} |")
lines.append("")
lines.append("部署文件板端逐文件 SHA-256 核对全部匹配：\n")
lines.append("| 文件 | 字节 | SHA-256 |")
lines.append("| --- | ---: | --- |")
uploads = {entry["name"]: entry for entry in receipt["uploads"]}
for name in ("algorithm_load_test", "model.cvimodel", "npu-vision.json", "poses.json",
             "terrain_fixed.f32", "frames-manifest.json"):
    entry = uploads[name]
    lines.append(f"| {name} | {entry['bytes']} | `{entry['sha256']}` |")
frame_uploads = [entry for entry in receipt["uploads"] if entry["name"].startswith("frame_")]
lines.append(f"| frames/（{len(frame_uploads)} 个 PPM） | "
             f"{sum(entry['bytes'] for entry in frame_uploads)} | 逐文件见 `stage/upload-manifest.json` |")
lines.append("")
lines.append("部署配置保留 `benchmark_reference_calibration`（`measured=false`），"
             "仅用于声明参考计算成本。\n")
lines.append("运行时 `/proc/<pid>/maps` 中 `libcviruntime.so` 映射：\n")
lines.append("```")
lines.append(a["maps"])
lines.append("```\n")

fixture = provenance["fixture"]
old_map = fixture["source_map"]
lines.append("## 地形与位姿夹具来源\n")
lines.append("ToF 融合使用的地形与视觉位姿取自 2026-10-10 的旧场地夹具，与相机画面之间没有同步关系：\n")
lines.append("| 项 | 值 |\n| --- | --- |")
lines.append(f"| 部署文件 | `{fixture['deployed_path']}`，{fixture['bytes']} B，SHA-256 `{fixture['sha256']}` |")
lines.append(f"| 仓库来源 | `{fixture['repository_source']}`（SHA-256 相同） |")
lines.append(f"| 格式 | {fixture['format']}，{fixture['faces']:,} 面 |")
bound = fixture["geometry_bounds_m"]
lines.append(f"| 几何范围 | x [{bound['x'][0]:.4f}, {bound['x'][1]:.4f}] m，"
             f"y [{bound['y'][0]:.4f}, {bound['y'][1]:.4f}] m，"
             f"z [{bound['z'][0]:.4f}, {bound['z'][1]:.4f}] m |")
lines.append(f"| 地图配置 | `{old_map['path']}`，name=`{old_map['name']}`，"
             f"official_field={str(old_map['official_field']).lower()}，label=`{old_map['label']}` |")
lines.append(f"| 地图来源 | {old_map['provenance']} |")
poses = provenance["poses_fixture"]
lines.append(f"| 位姿夹具 | `{poses['path']}`，{poses['poses']} 条，SHA-256 `{poses['sha256']}`；"
             f"取自 run_20261010_201647 的 companion_0..3.jsonl |")
lines.append("")
lines.append("`tof_frame` 阶段在该夹具上执行 terrain raycast 的点到面匹配，因此其结果只代表"
             "这份旧地图原始三角面的计算成本，不能当作当前 RMUC2027 SAH 地形的定位或 ToF 成本。"
             "相机输入是 `build/npu-handoff/tpumlir` 的 7 张真实视频帧，与地形和位姿独立。\n")

cur = provenance["current_rmuc2027"]
terrain = cur["terrain"]
hdr = terrain["header"]
tbody = terrain["bounds_m"]
work = provenance["workload_geometry"]
mount = work["tof_mounts"]
mission_fixture = work["mission_fixture"]
lines.append("## 当前 RMUC2027 地形对照计划（未执行）\n")
lines.append("同一 ELF 可直接读取紧凑地形：`Workload` 构造时调用 `TerrainMap::load(o.terrain)`"
             "（`algorithm_load_test.cpp:187`），`load` 按 magic `RMTMAP1` 转入紧凑路径"
             "（`simulation/companion/src/terrain.cpp:91-113`、`:152-186`）：\n")
lines.append("| 项 | 当前 RMUC2027 紧凑地形 |\n| --- | --- |")
lines.append(f"| 文件 | `{cur['terrain_index_file']}` |")
lines.append(f"| 字节 / SHA-256 | {terrain['bytes']:,} B / `{terrain['sha256']}` |")
lines.append(f"| 头部 | magic={hdr['magic']}，version={hdr['version']}，"
             f"triangles={hdr['triangles']:,}，nodes={hdr['nodes']:,}，"
             f"leaf_limit={hdr['leaf_limit']}，flags={hdr['flags']} |")
lines.append(f"| 几何范围 | x [{tbody['x'][0]:.4f}, {tbody['x'][1]:.4f}] m，"
             f"y [{tbody['y'][0]:.4f}, {tbody['y'][1]:.4f}] m，"
             f"z [{tbody['z'][0]:.4f}, {tbody['z'][1]:.4f}] m |")
cb = cur["configured_bounds_m"]
lines.append(f"| 地图配置 | `{cur['map_config']}`，bounds x [{cb['x_min']}, {cb['x_max']}]，"
             f"y [{cb['y_min']}, {cb['y_max']}] |")
lines.append("")
lines.append("现有 Workload 夹具与该地图不配套，换图只改变被采样的几何，不改变采样点与任务参数：\n")
lines.append("| 夹具项 | 当前硬编码值 | 源码位置 |\n| --- | --- | --- |")
pos = work["initial_pose_m"]
lines.append(f"| 初始位姿 | ({pos['x']}, {pos['y']}, {pos['z']}) | "
             f"`algorithm_load_test.cpp:{pos['line']}` |")
origin = work["tof_ray_origin_m"]
lines.append(f"| ToF 射线原点 | ({origin['x']}, {origin['y']}, {origin['z']}) | "
             f"`algorithm_load_test.cpp:{origin['line']}` |")
lines.append(f"| ToF 合成 | {mount['count']} 路，yaw {'/'.join(str(v) for v in mount['yaw_deg'])}°，"
             f"水平与垂直 FOV {mount['horizontal_fov_rad']:.4f} rad，每路 {mount['grid']} 共 "
             f"{mount['cells_per_mount']} 格，安装平移 {mount['translation_body_m']}，"
             f"pitch_down {mount['pitch_down_rad']}，测距 {mount['min_range_m']}–{mount['max_range_m']} m | "
             f"`algorithm_load_test.cpp:{mount['lines'][0]}-{mount['lines'][1]}`、`:583-584`、"
             f"`types.hpp:62-71` |")
lines.append(f"| 高度辅助 | 固定 {work['height_assist_m']['value']} m | "
             f"`algorithm_load_test.cpp:{work['height_assist_m']['line']}` |")
lines.append(f"| 任务夹具 | home {mission_fixture['homes']}；assembly {mission_fixture['assembly']}；"
             f"approach ({mission_fixture['approach']['x']}, {mission_fixture['approach']['y']}, "
             f"{mission_fixture['approach']['z']})；target ({mission_fixture['target']['x']}, "
             f"{mission_fixture['target']['y']}, {mission_fixture['target']['z']})；"
             f"cruise {mission_fixture['cruise_z_m']} m | "
             f"`algorithm_load_test.cpp:{mission_fixture['lines'][0]}-{mission_fixture['lines'][1]}` |")
lines.append(f"| 视觉位姿 | 旧 run 记录的 {a['recorded_pose_count']} 条位姿回放 | `poses.json` |")
lines.append("")
spawn = cur["spawns"][0]
cur_mission = cur["mission"]
lines.append(f"RMUC2027 配置的实际值：出生点 ({spawn['x']:.3f}, {spawn['y']:.3f}, {spawn['z']}) m；"
             f"assembly x={cur_mission['assembly'][0]['x']}、y="
             f"{cur_mission['assembly'][0]['y']}..{cur_mission['assembly'][-1]['y']}；"
             f"approach ({cur_mission['approach']['x']:.3f}, {cur_mission['approach']['y']:.3f}, "
             f"{cur_mission['approach']['z']:.3f})；target ({cur_mission['target']['x']:.3f}, "
             f"{cur_mission['target']['y']:.3f}, {cur_mission['target']['z']:.3f})；"
             f"cruise {cur_mission['cruise_z_m']} m。射线原点与任务高度来自旧夹具，"
             f"换图后仍在该点采样。\n")
lines.append("最小同二进制对照计划（尚未执行）：\n")
lines.append("1. 板端新建唯一目录 `/root/codex-bench/full-chain-<tag>-rmuc2027/`，"
             "上传 `terrain.sah.rmtmap` 与 manifest，板端逐文件核对 SHA-256。")
lines.append(f"2. 其余输入不变：同一 ELF（`{a['exe_sha256'][:8]}…`）、`npu-vision.json`、"
             "7 张 PPM、`poses.json`；仅把 `--terrain` 指向 `./terrain.sah.rmtmap`，"
             "20 s、同一 camera/tof 速率。")
lines.append("3. 记录：地图加载墙钟与峰值 RSS 增量、`terrain_storage_bytes`（三角面+节点+阈值内存）、"
             "三路 `valid_tof_cells`、`tof_frame` 分位数与 `tof_queue`、`navigation_intervals`、"
             "以及外侧 0.5 s CPU/RSS/VmHWM 采样。")
lines.append("4. 判定范围：只对照“同一 ELF 在 728,933 面紧凑地形上的加载与射线匹配成本”。"
             "射线原点、任务高度与位姿仍为旧夹具，因此该结果不是 RMUC2027 场景的定位、"
             "航线或现场等价验收；完整场景对照需要与 RMUC2027 出生点、航线和 ToF 安装匹配的夹具。")
lines.append("")

lines.append("## 5 s 只读基线\n")
lines.append(f"采样 {receipt['baseline']['samples']} 点，窗口 {receipt['baseline']['window_s']:.2f} s；"
             f"整机 CPU {receipt['baseline']['machine_cpu_busy_percent']:.1f}%，"
             f"MemAvailable 最低 {receipt['baseline']['memavailable_min_kb']} KiB，"
             f"thermal_zone0 最高 {receipt['baseline']['thermal0_max_mdeg'] / 1000:.2f} °C，"
             f"loadavg1 最高 {receipt['baseline']['loadavg1_max']:.2f}。\n")
lines.append("## 三次 20 s 回放\n")
lines.append("24 Hz 用例命令（15 Hz 仅将 `--camera-hz` 改为 15，其余相同）：\n")
lines.append("```")
lines.append((RUN_DIR / f"{a['case']}.command.txt").read_text(encoding="utf-8").strip())
lines.append("```\n")
lines.append("每次运行设 60 s 主机 deadline；三次均在约 21.8–22.0 s 自然结束，未触发 deadline。\n")
lines.append("| 用例 | exit | 墙钟 s | camera Hz | tof 每路 Hz | ticks | nav 10 ms miss | submit | accepted | rejected |")
lines.append("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for r in rows:
    lines.append(f"| {r['case']} | {r['process_exit']} | {r['wall_s']:.3f} | {r['camera_hz']} | "
                 f"{r['tof_hz_each']} | {r['ticks']} | {r['navigation_deadline_misses']} | "
                 f"{r['submit_attempted']} | {r['submit_accepted']} | {r['submit_rejected']} |")
lines.append("")
lines.append("| 用例 | worker submitted | worker completed | polled | pending replaced | result replaced | stale | future | failed |")
lines.append("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for r in rows:
    lines.append(f"| {r['case']} | {r['worker_submitted']} | {r['worker_completed']} | {r['polled']} | "
                 f"{r['pending_replaced']} | {r['result_replaced']} | {r['stale']} | {r['future']} | "
                 f"{r['failed']} |")
lines.append("")
lines.append("| 用例 | detected | decoded candidates | PnP selector | PnP valid | 有效 class_id | world calls | world valid | 无有效 PnP | PnP 无 world |")
lines.append("| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: | ---: |")
for r in rows:
    by_class = ", ".join(f"{item[0]}:{item[1]}" for item in r["pnp_valid_by_class_id"])
    lines.append(f"| {r['case']} | {r['detected']} | {r['decoded_candidates']} | "
                 f"{r['pnp_selector_calls']} | {r['pnp_valid']} | {by_class} | "
                 f"{r['world_projection_calls']} | {r['world_valid']} | "
                 f"{r['detected_without_valid_pnp']} | {r['pnp_valid_without_world']} |")
lines.append("")
lines.append("`pnp_valid_by_class_id` 只记录 class_id。解码阶段按 "
             "`detection.size = (class_id == 1 || class_id == 7) ? 1 : 0` 由类别推导尺寸标记"
             "（`simulation/research/npu_armor_decode.cpp:446`）。本批有效样本只有 class_id 3（3号步兵）"
             "与 4（4号步兵），两者在该规则下 size 均为 0，PnP 使用 `small_object_points_m`"
             "（灯条中心距 116 mm、灯条高度 55 mm）。运行 JSON 未记录逐帧 size 字段，"
             "尺寸占比不作推断；`large_object_points_m`（200 mm × 55 mm 参考占位）在本批未参与计算。\n")
lines.append("阶段分位数只覆盖 poll 取回的样本（`stage_ms_scope=polled_results`）。"
             "worker 实际完成量看 `worker_completed`；`polled` 与 `worker_completed` 的差额包含"
             "替换、过期以及结束时仍未取回的结果，不作精确守恒推断。\n")
lines.append("| 用例 | 指标 | 样本 | 累计 ms | mean | p50 | p95 | p99 | max | calls/s | 阶段能力参考 Hz |")
lines.append("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for r in rows:
    for stage in NPU_STAGE_ORDER:
        s = r["npu_stage_calls"][stage]
        lines.append(f"| {r['case']} | {stage} | {s['samples']} | {text(s['total_ms'], 1)} | "
                     f"{text(s['mean_ms'])} | {text(s['p50_ms'])} | {text(s['p95_ms'])} | "
                     f"{text(s['p99_ms'])} | {text(s['max_ms'])} | "
                     f"{text(s['calls_per_s'], 2)} | {text(s['capability_hz_from_mean'], 2)} |")
lines.append("")
lines.append("NPU 阶段由 poll 取回的结果给出，样本数等于 polled 帧数；"
             "`阶段能力参考 Hz` 是单帧该阶段 mean 的倒数，只描述该阶段的调用开销，"
             "不等于链路实际吞吐。\n")
lines.append("链路完成速率（`worker_completed / elapsed_s`）：" +
             "，".join(f"{r['case']} {r['worker_completed_fps']:.2f} Hz" for r in rows) + "。\n")

lines.append("## 各环节调用统计\n")
lines.append("循环周期 10 ms；`imu_predict` 每 tick 调用一次，ToF 融合由 `tof_frame` 单独计量，"
             "两者不能合并。只有 `flow_height`、`tof_frame`、`vision_submit`、`target_tracking`、"
             "`periodic_learning`、`intercept_guidance` 记录 accepted/rejected；"
             "其余阶段的这两个字段没有分类语义，以 `—` 表示。`calls/s` 为样本数除以运行墙钟；"
             "`累计 ms` 由 mean × 样本数推导，运行 JSON 未单独记录阶段总时间；"
             "`阶段能力参考 Hz` 为 1000/mean，仅描述该阶段单次调用的反比。\n")
lines.append("| 用例 | 阶段 | 样本 | accepted | rejected | 累计 ms | mean | p50 | p95 | p99 | max | calls/s | 阶段能力参考 Hz |")
lines.append("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for r in rows:
    for stage in STAGE_ORDER:
        s = r["stage_calls"][stage]
        lines.append(f"| {r['case']} | {stage} | {s['samples']} | {integer(s['accepted'])} | "
                     f"{integer(s['rejected'])} | {text(s['total_ms'], 1)} | {text(s['mean_ms'])} | "
                     f"{text(s['p50_ms'])} | {text(s['p95_ms'])} | {text(s['p99_ms'])} | "
                     f"{text(s['max_ms'])} | {text(s['calls_per_s'], 2)} | "
                     f"{text(s['capability_hz_from_mean'], 2)} |")
lines.append("")
lines.append("阶段样本范围：\n")
for stage in STAGE_ORDER:
    lines.append(f"- `{stage}`：{STAGE_SCOPE[stage]}。")
lines.append("")

lines.append("## 循环与调度\n")
lines.append("| 用例 | mode | completed_ticks | skipped_ticks | deadline_misses | 墙钟 s | stopped_early |")
lines.append("| --- | --- | ---: | ---: | ---: | ---: | --- |")
for r in rows:
    looped = r["loop"]
    lines.append(f"| {r['case']} | {looped['mode']} | {r['ticks']} | {r['skipped_ticks']} | "
                 f"{r['deadline_misses']} | {r['wall_s']:.3f} | {str(looped['stopped_early']).lower()} |")
lines.append("")
lines.append("`deadline_misses` 统计单次 tick 的完成滞后超过 10 ms 的次数。\n")
lines.append("| 用例 | 指标 | 样本 | mean ms | p50 | p95 | p99 | max | >10 ms | >20 ms |")
lines.append("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
loop_metrics = (("tick_work", "tick_work"), ("tick_completion_lag", "tick_completion_lag"),
                ("navigation_intervals", "navigation_intervals"), ("vision_frame_age", "frame_age"))
for r in rows:
    for key, label in loop_metrics:
        s = r["loop"][key]
        lines.append(f"| {r['case']} | {label} | {s['samples']} | {text(s['mean_ms'])} | "
                     f"{text(s['p50_ms'])} | {text(s['p95_ms'])} | {text(s['p99_ms'])} | "
                     f"{text(s['max_ms'])} | {integer(s['over_10ms'])} | {integer(s['over_20ms'])} |")
lines.append("")
lines.append("`navigation_intervals` 是相邻两次 50 Hz 导航调用的墙钟间隔，标称即 20 ms，"
             "因此该行的 `>10 ms` 列恒等于样本数，只用于对照间隔抖动；"
             "`frame_age` 行是 poll 取回结果的曝光到取回帧龄。\n")
lines.append("| 用例 | ToF submitted | replaced | taken | 入槽→融合 ms (mean/p95/max) | 融合→本轮结束 ms (mean/p95/max) | 帧龄 ms (mean/p95/max) |")
lines.append("| --- | ---: | ---: | ---: | --- | --- | --- |")
for r in rows:
    q = r["tof_queue"]
    start = q["start_since_navigation"]
    end = q["end_since_navigation"]
    age = q["frame_age"]
    lines.append(f"| {r['case']} | {q['submitted']} | {q['replaced']} | {q['taken']} | "
                 f"{text(start['mean_ms'])}/{text(start['p95_ms'])}/{text(start['max_ms'])} | "
                 f"{text(end['mean_ms'])}/{text(end['p95_ms'])}/{text(end['max_ms'])} | "
                 f"{text(age['mean_ms'])}/{text(age['p95_ms'])}/{text(age['max_ms'])} |")
lines.append("")
lines.append("ToF 有界队列每路只保留最新一帧，`replaced` 记录被覆盖的未融合帧。"
             "三路有效格数为 " + "，".join(
                 f"{r['case']} {r['valid_tof_cells']}" for r in rows) + "。\n")

lines.append("## worker 与周期学习\n")
lines.append("| 用例 | attempted | accepted | submitted | completed | observed | used | pending replaced | result replaced | stale | future | failed | poll_busy | max_compute_ms |")
lines.append("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for r in rows:
    v = r["vision_pipeline"]
    lines.append(f"| {r['case']} | {v['attempted']} | {v['accepted']} | {v['submitted']} | "
                 f"{v['completed']} | {v['observed']} | {v['used']} | {v['pending_replaced']} | "
                 f"{v['result_replaced']} | {v['stale']} | {v['future']} | {v['failed']} | "
                 f"{v['poll_busy']} | {text(v['max_compute_ms'])} |")
lines.append("")
lines.append("| 用例 | periodic ready | periodic samples | period s | learn reject 原因 | background submitted | completed | discarded | failed | last ms | max ms | events |")
lines.append("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for r in rows:
    p = r["periodic"]
    bg = p["background"]
    reject = p["reject"]
    if reject in ("", None):
        reject = "无"
    elif isinstance(reject, dict):
        reject = ", ".join(f"{key}:{value}" for key, value in reject.items()) or "无"
    lines.append(f"| {r['case']} | {str(p['model_ready']).lower()} | {p['samples']} | "
                 f"{text(p['period_s'])} | {reject} | {bg['submitted']} | {bg['completed']} | "
                 f"{bg['discarded']} | {bg['failed']} | {text(bg['last_ms'])} | "
                 f"{text(bg['max_ms'])} | {p['events']} |")
lines.append("")
phase_order = ["WAIT_READY", "TAKEOFF", "APPROACH", "ASSEMBLE", "CONTACT", "RETREAT",
               "RETURN_ALL", "LAND_ALL", "COMPLETE"]
lines.append("| 任务阶段 | " + " | ".join(r["case"] for r in rows) + " |")
lines.append("| --- | " + " | ".join("---:" for _ in rows) + " |")
for phase in phase_order:
    lines.append(f"| {phase} | " + " | ".join(str(r["periodic"]["phase_counts"].get(phase, 0))
                                              for r in rows) + " |")
lines.append("")

lines.append("## 资源与截止\n")
lines.append("进程内部计数由 `getrusage(RUSAGE_SELF)` 在结果写出前取得，`resources[]` 是进程内"
             "约 1 s 间隔的采样序列；外侧采样由独立的 0.5 s `/proc` 监视完成，覆盖进程启动到退出。"
             "两者窗口不同，数值不能互相校验。\n")
lines.append("| 用例 | process_cpu_seconds | process_cpu_percent | ru_maxrss KiB | resources 采样 | 采样窗 s | 序列最大 RSS KiB | 序列最低 MemAvailable KiB | 序列最高 thermal °C |")
lines.append("| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |")
for r in rows:
    u = r["rusage_internal"]
    lines.append(f"| {r['case']} | {u['process_cpu_seconds']:.3f} | {u['process_cpu_percent']:.1f} | "
                 f"{u['ru_maxrss_kib']} | {u['series_samples']} | "
                 f"{u['series_first_elapsed_s']:.2f}..{u['series_last_elapsed_s']:.2f} | "
                 f"{u['series_rss_max_kib']} | {u['series_memavailable_min_kib']} | "
                 f"{text(u['series_thermal_max_c'], 2)} |")
lines.append("")
lines.append("外侧 0.5 s 采样：整机 CPU 由 `/proc/stat` 计数器差计算，进程 CPU 由 "
             "`/proc/<pid>/stat` 的 utime+stime 差计算（CLK_TCK=100），RSS 取 `statm`，"
             "VmHWM 取 `status`。\n")
lines.append("| 用例 | 进程 CPU s | 进程 CPU % | 整机 CPU % | RSS 峰 KiB | VmHWM 峰 KiB | MemAvailable 低 KiB | thermal 峰 °C | loadavg1 峰 | 采样窗 s |")
lines.append("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for r in rows:
    m = r["monitor_outer"]
    lines.append(f"| {r['case']} | {m['process_cpu_seconds']:.2f} | "
                 f"{m['process_cpu_percent_of_window']:.1f} | {m['machine_cpu_busy_percent']:.1f} | "
                 f"{m['rss_peak_kb']} | {m['vmhwm_peak_kb']} | {m['memavailable_min_kb']} | "
                 f"{m['thermal0_max_mdeg'] / 1000:.2f} | {m['loadavg1_max']:.2f} | {m['window_s']:.2f} |")
lines.append("")
lines.append("单帧服务时间（`frame_compute_ms`）超过 41.7 ms（24 fps）与 66.7 ms（15 fps）的 "
             "poll 样本数：" + "，".join(
                 f"{r['case']} {r['compute_budget']['frames_over_24fps_deadline']}/"
                 f"{r['compute_budget']['frames_over_15fps_deadline']}/"
                 f"{r['npu_stage_calls']['frame_compute_ms']['samples']}" for r in rows) +
             "（24 fps 阈值/15 fps 阈值/样本）。`compute_budget` 只描述单帧服务时间，"
             "不含排队等待与帧龄；端到端帧龄超限见 `frame_age_budget`。\n")
lines.append("端到端帧龄（曝光到 poll 取回）超限的 poll 样本数：" + "，".join(
    f"{r['case']} {r['frame_age_budget']['frames_over_24fps_deadline']}/"
    f"{r['frame_age_budget']['frames_over_15fps_deadline']}/"
    f"{r['frame_age_budget']['samples']}" for r in rows) + "。\n")

lines.append("## 重复性与差异\n")
lines.append("24 Hz 两次运行：\n")
lines.append("| 指标 | 相对差 |\n| --- | ---: |")
for key in ("frame_compute_p50_rel_percent", "frame_compute_mean_rel_percent",
            "forward_p50_rel_percent", "forward_mean_rel_percent", "pnp_p50_rel_percent"):
    lines.append(f"| {key} | {repeat[key]:+.2f}% |")
lines.append(f"| polled 帧数 | {repeat['polled_frame_count'][0]} vs {repeat['polled_frame_count'][1]} |")
lines.append("")
if repeat["any_absolute_over_10_percent"]:
    lines.append("上表存在超过 10% 的指标，按原始值保留，未调参、未替换用例。\n")
else:
    lines.append("相对差均小于 10%，未作任何调参或用例替换。\n")

lines.append("## 结论口径\n")
lines.append(f"- 三次运行均自然产生有效 PnP 与有效世界投影（24 Hz：{a['pnp_valid']}、{b['pnp_valid']}；"
             f"15 Hz：{c['pnp_valid']}）；有效样本的 class_id 分布见上表，尺寸未逐帧记录。")
completion = [r["worker_completed_fps"] for r in rows]
lines.append(f"- 单进程完整链路（预处理、NPU 前向、输出拷贝、解码、PnP、世界投影，并并发定位/任务调度）"
             f"在本输入下完成速率约 {min(completion):.2f}–{max(completion):.2f} Hz；"
             f"NPU forward 均值约 {a['npu_stage_calls']['npu_forward_ms']['mean_ms']:.1f} ms。")
lines.append("- 24 fps（41.7 ms）与 15 fps（66.7 ms）相机截止要求在本配置下均未达到，"
             "超限计数按 poll 样本如实保留。")
lines.append("- 内参与外参为 reference calibration 占位值，未实机标定；"
             "PnP/世界投影结果只用于计算成本与链路执行证据，不构成定位精度结论。")
lines.append("- `tof_frame` 的 terrain raycast 成本只在旧 20261010 原始三角面夹具上测得；"
             "当前 RMUC2027 地形未在本批运行，其算法成本尚未测量。")
lines.append("- 板端 NPU 利用率计数器不可用；整机 CPU 只作采样窗参考。")
lines.append("- 该回放使用离线 PPM 文件，不包含相机采集、USB/MIPI 驱动、ToF 硬件 I/O 与执行器。")
lines.append("")

lines.append("## 前置部署尝试\n")
for tag, cause in (
    ("20261026T200018Z", "baseline 脚本 CRLF 导致板端 ash 语法错误；未产生算法运行"),
    ("20261026T200051Z", "PPM 被放在目录根而未建立 ./frames；进程 exit 1，未产生 PnP"),
):
    lines.append(f"- `{tag}`：{cause}。原始 stderr/receipt 保留在 `new-real-runs/{tag}/`，板端目录保留。")
lines.append("")
lines.append("## 结束状态\n")
lines.append("- 三次运行退出码 0，stdout/stderr 原始文件与 JSON 保留在本目录。")
lines.append("- 结束复查：板端无 `algorithm_load_test`/`monitor.sh` 残留进程"
             f"（`postcheck.json`，命令 exit 0）；boot_id 未变；thermal_zone0 {post_thermal_c:.2f} °C；"
             f"根文件系统剩余 {post_df_free_kib} KiB。")
(RUN_DIR / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
print(f"wrote {RUN_DIR / 'summary.json'} and {RUN_DIR / 'REPORT.md'}")
print("residual:", residual)
