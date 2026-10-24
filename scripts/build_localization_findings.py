"""由修正后的定位结果 JSON 重新生成 localization-findings.md 与 localization-manifest.json。

只读取原始 JSON，不写入原始数据。默认读取入库副本
`docs/research-20261023/results/localization-study.json`，缺失时回退到
`build/research-20261023/localization-transit.json`。

用法：

    python scripts/build_localization_findings.py
    python scripts/build_localization_findings.py --check
"""

from __future__ import annotations

import argparse
import hashlib
import json
import statistics
from pathlib import Path

WINDOW_ORDER = ["transit", "landing"]
SCENARIO_ORDER = ["ideal", "noise", "occluders", "combined", "adverse", "blackout"]
SCENARIO_LABELS = {
    "ideal": "ideal",
    "noise": "noise",
    "occluders": "occluders",
    "combined": "combined",
    "adverse": "adverse",
    "blackout": "blackout",
}
FUSION_ORDER = ["tof_imu_height", "tof_flow_imu_height"]
FUSION_LABELS = {
    "tof_imu_height": "ToF+IMU+高度辅助",
    "tof_flow_imu_height": "ToF+IMU+高度辅助+光流",
}
COMM_ORDER = ["on", "intermittent", "off"]

RESULTS_COPY = Path("docs") / "research-20261023" / "results" / "localization-study.json"
BUILD_JSON = Path("build") / "research-20261023" / "localization-transit.json"
BUILD_TRACE = Path("build") / "research-20261023" / "localization-transit.trace.jsonl"
FINDINGS = Path("docs") / "research-20261023" / "localization-findings.md"
MANIFEST = Path("docs") / "research-20261023" / "localization-manifest.json"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_text_lf(path: Path, text: str) -> None:
    """以 LF 行尾写入文本，使工作区字节与 git 索引一致，便于哈希复核。"""
    with path.open("w", encoding="utf-8", newline="\n") as handle:
        handle.write(text)


def mean(values):
    values = [value for value in values if value is not None]
    return statistics.fmean(values) if values else None


def f(value, digits=4):
    return "—" if value is None else f"{value:.{digits}f}"


def signed(value, digits=5):
    return "—" if value is None else f"{value:+.{digits}f}"


class Data:
    def __init__(self, root: Path):
        self.root = root
        self.path = (root / RESULTS_COPY) if (root / RESULTS_COPY).is_file() else (root / BUILD_JSON)
        self.raw = json.loads(self.path.read_text(encoding="utf-8"))
        self.runs = self.raw["runs"]
        self.sensor = self.raw["sensor_model"]

    def select(self, window=None, scenario=None, fusion=None, communication=None):
        rows = self.runs
        if window is not None:
            rows = [row for row in rows if row["window"] == window]
        if scenario is not None:
            rows = [row for row in rows if row["scenario"] == scenario]
        if fusion is not None:
            rows = [row for row in rows if row["fusion"] == fusion]
        if communication is not None:
            rows = [row for row in rows if row["comm"] == communication]
        return rows

    def longest_invalid(self, row):
        values = [entry.get("longest_invalid_s") for entry in row.get("vehicles") or []]
        values = [value for value in values if value is not None]
        return max(values) if values else None


def sensor_tables(data: Data):
    rows = []
    for window in WINDOW_ORDER:
        for scenario in SCENARIO_ORDER:
            group = [
                row
                for row in data.sensor
                if row["window"] == window and row["scenario"] == scenario
            ]
            if not group:
                continue
            rays = sum(row["rays"] for row in group)
            occluded = sum(row["robot_occluded_rays"] for row in group)
            blackout = sum(row.get("vehicle0_blackout") or 0 for row in group)
            rows.append(
                [
                    window,
                    scenario,
                    f"{rays}",
                    f(100 * occluded / rays, 2),
                    f(100 * sum(row["no_return"] for row in group) / rays, 1),
                    f(100 * sum(row["dropped"] for row in group) / rays, 2),
                    f(100 * sum(row["out_of_range"] for row in group) / rays, 2),
                    f"{blackout}",
                    f(100 * sum(row["valid_returns"] for row in group) / rays, 1),
                ]
            )
    return rows


def terrain_tables(data: Data):
    rows = []
    for window in WINDOW_ORDER:
        for scenario in SCENARIO_ORDER:
            group = [
                row
                for row in data.sensor
                if row["window"] == window and row["scenario"] == scenario
            ]
            if not group:
                continue
            rows.append(
                [
                    window,
                    scenario,
                    signed(mean([row["terrain_error_mean_m"] for row in group])),
                    f(mean([row["terrain_error_std_m"] for row in group])),
                    signed(mean([row["terrain_error_p50_m"] for row in group])),
                    signed(mean([row["terrain_error_p95_m"] for row in group])),
                    f(mean([row["terrain_error_absmax_m"] for row in group])),
                ]
            )
    return rows


def uwb_tables(data: Data):
    rows = []
    for window in WINDOW_ORDER:
        for scenario in SCENARIO_ORDER:
            for communication in ("on", "intermittent"):
                group = data.select(window=window, scenario=scenario, communication=communication)
                if not group:
                    continue
                calls = sum(row["uwb_calls"] for row in group)
                accepted = sum(row["uwb_accepted"] for row in group)
                reasons = {}
                for row in group:
                    for name, count in (row.get("uwb_rejections") or {}).items():
                        reasons[name] = reasons.get(name, 0) + count
                top = sorted(reasons.items(), key=lambda item: item[1], reverse=True)[:3]
                rows.append(
                    [
                        window,
                        scenario,
                        communication,
                        f"{mean([row['uwb_calls'] for row in group]):.0f}",
                        f"{mean([row['uwb_accepted'] for row in group]):.1f}",
                        f(100 * accepted / calls, 2) if calls else "—",
                        ", ".join(f"{name}={count}" for name, count in top),
                    ]
                )
    return rows


def precision_tables(data: Data):
    rows = []
    for window in WINDOW_ORDER:
        for scenario in SCENARIO_ORDER:
            for fusion in FUSION_ORDER:
                off = data.select(window=window, scenario=scenario, fusion=fusion, communication="off")
                on = data.select(window=window, scenario=scenario, fusion=fusion, communication="on")
                inter = data.select(
                    window=window, scenario=scenario, fusion=fusion, communication="intermittent"
                )
                if not off or not on:
                    continue
                by_seed = {row["seed"]: row for row in off}
                on_by_seed = {row["seed"]: row for row in on}
                inter_by_seed = {row["seed"]: row for row in inter}
                deltas_on = []
                deltas_inter = []
                for seed, row in sorted(by_seed.items()):
                    if seed in on_by_seed:
                        deltas_on.append(on_by_seed[seed]["xy_rmse_m"] - row["xy_rmse_m"])
                    if seed in inter_by_seed:
                        deltas_inter.append(
                            inter_by_seed[seed]["xy_rmse_m"] - row["xy_rmse_m"]
                        )
                rows.append(
                    [
                        window,
                        scenario,
                        FUSION_LABELS[fusion],
                        f(mean([row["xy_rmse_m"] for row in off])),
                        f(mean([row["xy_rmse_m"] for row in on])),
                        f(mean([row["xy_rmse_m"] for row in inter])),
                        f(mean(deltas_on))
                        + " ("
                        + ", ".join(signed(value, 4) for value in deltas_on)
                        + ")",
                        f(mean(deltas_inter)),
                        f(mean([row["xy_valid_fraction"] for row in off]), 3),
                        f(mean([row["xy_valid_fraction"] for row in on]), 3),
                        f(mean([data.longest_invalid(row) for row in off]), 2),
                        f(mean([data.longest_invalid(row) for row in on]), 2),
                    ]
                )
    return rows


def quality_tables(data: Data, threshold=0.5):
    rows = []
    for window in WINDOW_ORDER:
        for scenario in SCENARIO_ORDER:
            for fusion in FUSION_ORDER:
                for communication in ("off", "on"):
                    group = data.select(
                        window=window, scenario=scenario, fusion=fusion, communication=communication
                    )
                    if not group:
                        continue
                    if mean([row["max_xy_error_m"] for row in group]) < threshold:
                        continue
                    rows.append(
                        [
                            window,
                            scenario,
                            FUSION_LABELS[fusion],
                            communication,
                            f(mean([row["xy_p95_m"] for row in group])),
                            f(mean([row["max_xy_error_m"] for row in group])),
                            f(mean([row["false_valid_fraction"] for row in group])),
                            f(mean([row["common_drift_rmse_m"] for row in group])),
                            f(mean([row["pair_relative_rmse_m"] for row in group])),
                        ]
                    )
    return rows


def worst_run(data: Data):
    """两个窗口合计、水平 RMSE 最大的一次运行。"""
    rows = [row for row in data.runs if row["xy_rmse_m"] is not None]
    return max(rows, key=lambda row: row["xy_rmse_m"])


def divergence_count(data: Data, threshold=1.0):
    return sum(1 for row in data.runs if row["xy_rmse_m"] > threshold)


def markdown(data: Data) -> str:
    raw = data.raw
    windows = {entry["name"]: entry for entry in raw["windows"]}
    transit = windows["transit"]
    landing = windows["landing"]
    diagnostics = {entry["window"]: entry for entry in raw["input_diagnostics"]}

    def rmse(window, scenario, fusion, communication):
        group = data.select(
            window=window, scenario=scenario, fusion=fusion, communication=communication
        )
        return mean([row["xy_rmse_m"] for row in group])

    def valid(window, scenario, fusion, communication):
        group = data.select(
            window=window, scenario=scenario, fusion=fusion, communication=communication
        )
        return mean([row["xy_valid_fraction"] for row in group])

    worst = worst_run(data)
    sensors = sensor_tables(data)
    terrain = terrain_tables(data)
    uwb = uwb_tables(data)
    precision = precision_tables(data)
    quality = quality_tables(data)

    accept_rates = [
        float(row[5]) for row in uwb if row[2] == "on" and row[5] != "—"
    ]
    flow_deltas = []
    for scenario in SCENARIO_ORDER:
        for seed in sorted({row["seed"] for row in data.runs}):
            on = data.select(
                window="transit",
                scenario=scenario,
                fusion="tof_flow_imu_height",
                communication="on",
            )
            off = data.select(
                window="transit",
                scenario=scenario,
                fusion="tof_flow_imu_height",
                communication="off",
            )
            on_map = {row["seed"]: row["xy_rmse_m"] for row in on}
            off_map = {row["seed"]: row["xy_rmse_m"] for row in off}
            if seed in on_map and seed in off_map:
                flow_deltas.append(on_map[seed] - off_map[seed])

    occluders = [row for row in data.sensor if row["scenario"] == "occluders"]
    transit_occlusion = mean(
        [100 * row["robot_occluded_fraction"] for row in occluders if row["window"] == "transit"]
    )
    landing_occlusion = mean(
        [100 * row["robot_occluded_fraction"] for row in occluders if row["window"] == "landing"]
    )

    lines = []
    lines += ["# 四机定位与通信消融结果", ""]
    lines += [
        "实验程序：`simulation/research/localization_study.cpp`（目标 `localization_study`）。",
        f"结果数据：入库副本 `docs/research-20261023/results/localization-study.json`"
        f"（原始产物 `build/research-20261023/localization-transit.json`，"
        f"SHA-256 `{sha256(data.path)}`）。",
        "共享场景与噪声配置：`simulation/research/scenarios.json`；"
        "共享 ToF 误差模型：`simulation/research/tof_error_model.hpp`。",
        "",
        "本文件对应当前版本（含 2026-10-24 的 ToF 曝光几何与窗口内相对时间修正），"
        "修正前产物保留在 `build/research-20261023/pre-fix-20261023/`，本文不再引用其数值。",
        "",
    ]

    lines += ["## 结论", ""]
    lines += [
        "在本次配置下，协同 UWB 更新对定位结果的影响取决于本地地图解是否已经成立，"
        "而不是稳定带来提升。",
        "",
        "当 ToF+IMU+高度辅助组的地图解未收敛时，开启通信会把估计拉回绝对参考：transit 窗 "
        f"`noise` 场景 RMSE 由 {f(rmse('transit','noise','tof_imu_height','off'))} m 降到 "
        f"{f(rmse('transit','noise','tof_imu_height','on'))} m，"
        f"`combined` 由 {f(rmse('transit','combined','tof_imu_height','off'))} m 降到 "
        f"{f(rmse('transit','combined','tof_imu_height','on'))} m，"
        f"`blackout` 由 {f(rmse('transit','blackout','tof_imu_height','off'))} m 降到 "
        f"{f(rmse('transit','blackout','tof_imu_height','on'))} m，"
        f"有效比例由 {f(valid('transit','noise','tof_imu_height','off'),3)} 附近升到 "
        f"{f(valid('transit','noise','tof_imu_height','on'),3)}。"
        "这类收益的实质是补上缺失的绝对参考，而不是在已经收敛时提高精度。",
        "",
        f"当本地解已经成立时，估计器以 `independent_map_preferred` 为由拒绝绝大多数队友更新，"
        f"`on` 条件接受率为 {min(accept_rates):.2f}%–{max(accept_rates):.2f}%；"
        "在光流组里，少数被接受的更新还会带来轻微劣化：transit 窗各场景的 RMSE 配对差值"
        f"（on − off）为 {signed(min(flow_deltas),4)} 至 {signed(max(flow_deltas),4)} m，"
        "`false_valid_fraction` 与 `common_drift_rmse_m` 同步上升。",
        "",
        f"`adverse` transit 是本次最差工况：ToF+IMU+高度辅助组 off 为 "
        f"{f(rmse('transit','adverse','tof_imu_height','off'))} m、on 为 "
        f"{f(rmse('transit','adverse','tof_imu_height','on'))} m；全批最差单次运行为 "
        f"{SCENARIO_LABELS[worst['scenario']]} / {FUSION_LABELS[worst['fusion']]} / "
        f"{worst['comm']} / 种子 {worst['seed']}，RMSE {f(worst['xy_rmse_m'])} m、"
        f"单点最大误差 {f(worst['max_xy_error_m'])} m、总有效率 "
        f"{f(worst['xy_valid_fraction'],3)}。大测距噪声下少量被接受的 UWB 更新会与地图解"
        "互相牵引，因此不能把“开启通信”当作单调改善。",
        "",
        f"遮挡方面，真实地面机器人在巡航段遮住 {f(transit_occlusion,2)}% 的 ToF 射线，"
        f"在降落段只有 {f(landing_occlusion,2)}%：20° 下俯、4 m 量程的射线扇面在 2.2 m "
        "巡航高度上多数越过 0.4–1.1 m 高的地面占位，只有近距离通过和下降段才会产生遮挡。"
        "托盘平台上的非比赛站位（`pressure_robots`）本次未纳入六个场景。",
        "",
        f"本批两个窗口共 {len(data.runs)} 条运行，其中水平 RMSE 超过 1.0 m 的有 "
        f"{divergence_count(data)} 条；发散样本与分位数同时报告，中位数不能代表它们。",
        "",
    ]

    lines += ["## 方法与输入", ""]
    lines += [
        f"轨迹为一次真实 RMUC2027 运行 `{raw['trajectory']['path']}`："
        f"{raw['trajectory']['vehicles']} 车，跨度 {raw['trajectory']['span_s']:.2f} s，"
        f"插值到 {int(raw['trajectory']['interpolation_step_s']*1000)} ms。"
        "速度与加速度由插值位置做跨度 "
        f"{raw['trajectory']['kinematics_smoothing_span_s']} s 的中心差分得到，"
        "避免日志间隔抖动造成伪加速度。",
        "",
        f"地形为 `{raw['terrain']['path']}`（加载后 {raw['terrain']['triangles']} 面）。"
        "传感器与估计器先验使用同一份网格与外参。",
        "",
    ]
    geometry = raw["tof_geometry"]
    initialization = raw["initialization"]
    rates = raw["rates_hz"]
    noise = raw["sensor_noise"]
    lines += [
        "| 项 | 取值 |",
        "| --- | --- |",
        "| 主循环 | 100 Hz |",
        f"| IMU | {rates['imu']:.0f} Hz，加速度固定偏差 {noise['imu_accel_bias_mps2']} m/s² + "
        f"白噪声 {noise['imu_accel_white_mps2']} m/s²，yaw 固定偏差 {noise['imu_yaw_bias_rad']} rad + "
        f"白噪声 {noise['imu_yaw_white_rad']} rad，roll/pitch 恒为 0 |",
        f"| 高度辅助 | {rates['height_assist']:.0f} Hz，带噪真值高度，白噪声 "
        f"{noise['height_white_m']} m，来源 `SIM_HEIGHT_ASSIST` |",
        f"| 光流 | {rates['optical_flow']:.0f} Hz，机体系速度，比例 {noise['flow_scale']}，"
        f"白噪声 {noise['flow_white_mps']} m/s |",
        f"| ToF | {rates['tof']:.0f} Hz × {int(rates['tof_sensors'])} 传感器，"
        f"{int(geometry['cells']**0.5)}×{int(geometry['cells']**0.5)}，"
        f"FOV {geometry['horizontal_fov_rad']*180/3.141592653589793:.0f}°，安装 yaw "
        f"0/±120°，半径 {geometry['radius_m']} m，pitch_down "
        f"{geometry['pitch_down_rad']:.3f} rad，量程 "
        f"{geometry['min_range_m']}–{geometry['max_range_m']} m，未归一化射线保持轴向深度 |",
        f"| UWB | {rates['uwb']:.0f} Hz，距离噪声 {noise['uwb_range_sigma_m']} m，"
        f"方位噪声 {noise['uwb_bearing_sigma_rad']} rad，无固定基站 |",
        f"| 初值 | 位置偏移 ({initialization['offset_m'][0]}, {initialization['offset_m'][1]}) m，"
        f"yaw 偏移 {initialization['yaw_offset_rad']} rad，协方差对角 "
        f"{initialization['covariance_diagonal']}，运行中不重置真值 |",
        f"| 评分窗 | `evaluation_start_s={windows['transit']['evaluation_start_s']}` 为绝对世界秒；"
        f"两个窗口起点（{transit['start_s']:.0f} s / {landing['start_s']:.0f} s）均晚于它，"
        "未裁剪任何样本，评分覆盖整个窗口 |",
        f"| 窗口 | `transit` 起 {transit['start_s']:.0f} s 长 {transit['seconds']:.0f} s"
        f"（评分 [{transit['start_s']:.0f}, {transit['start_s']+transit['seconds']:.0f}] s）；"
        f"`landing` 起 {landing['start_s']:.0f} s 长 {landing['seconds']:.0f} s"
        f"（评分 [{landing['start_s']:.0f}, {landing['start_s']+landing['seconds']:.0f}] s） |",
        "",
    ]
    lines += [
        "ToF 逐像素误差直接调用共享模型 `MakeTofNoiseDevice` / `MakeTofFrameError` / "
        "`ApplyTofPixel`：设备固定偏差与比例按 (种子, 车辆, 传感器) 整段恒定，"
        "帧公共误差同帧 64 像素共享，逐像素白噪声标准差为 "
        "`noise_std_m + range_sigma_per_m · d`（`range_sigma_per_m` 单位为 m/m、无量纲），"
        "越界与丢弃一律标记无效且不限幅。随机量由键派生，回调顺序不影响同帧结果。",
        "",
        "ToF 曝光几何在帧时间戳对应的轨迹位置与 yaw 处取样；窗口内 "
        f"`tof_geometry_time_offset_max_s` 为 "
        f"{max(entry['tof_geometry_time_offset_max_s'] for entry in raw['input_diagnostics']):.2e} s，"
        "由微秒级时间戳取整产生（修正前为 6.67e-3 s）。黑障与定时断链按窗口内相对秒施加："
        f"transit 有效区间 [{transit['vehicle0_blackout_effective_s']['start_s']:.0f}, "
        f"{transit['vehicle0_blackout_effective_s']['end_s']:.0f}] s、"
        f"landing 有效区间 [{landing['vehicle0_blackout_effective_s']['start_s']:.0f}, "
        f"{landing['vehicle0_blackout_effective_s']['end_s']:.0f}] s。",
        "",
    ]
    lines += [
        "六个场景与三档剖面：",
        "",
        "| 场景 | 剖面 | 机器人 | 说明 |",
        "| --- | --- | --- | --- |",
        "| ideal | ideal | 0 | 无噪声、无占位 |",
        "| noise | nominal | 0 | 仅测距误差 |",
        "| occluders | ideal | 9 | 理想测距 + 地面占位 |",
        "| combined | nominal | 9 | 测距误差 + 地面占位 |",
        "| adverse | adverse | 9 | 恶劣测距 + 地面占位 |",
        "| blackout | nominal | 9 | 叠加 0 号机 ToF 窗口内相对 8–16 s 黑障 |",
        "",
        "通信条件：`on` 在本地传感器更新后发布估计器快照、再融合全部队友链路；"
        "`off` 不调用 `fuseUwb`；`intermittent` 额外 30% 丢包并在窗口内相对 8–16 s "
        "断开 0 号机链路（超出窗口长度时截断）。队友位姿、协方差与参考来源字段全部来自"
        "各估计器快照，不含真值。三个通信条件共用同一组量测：同 (窗口, 场景, 种子) 的"
        "输入指纹 FNV-1a 完全一致（契约测试逐组校验）。",
        "",
    ]
    profiles = raw["profiles"]
    lines += [
        "剖面取值来自 `scenarios.json`：nominal 为 "
        + ", ".join(f"`{key}={profiles['nominal'][key]}`" for key in sorted(profiles["nominal"]))
        + "；adverse 为 "
        + ", ".join(f"`{profiles['adverse'][key]}`" for key in sorted(profiles["adverse"]))
        + "；ideal 六项全为 0。",
        "",
    ]

    lines += ["## 传感器模型", ""]
    lines += [
        "每个 (窗口, 场景) 聚合 3 个种子。`rays` 为 3 个种子的射线总数，其余为占该窗口的比例。",
        "",
        "| 窗口 | 场景 | rays | 机器人遮挡 % | 无回波 % | 丢弃 % | 越界 % | 黑障像素 | 有效返回 % |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in sensors:
        lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
    lines += [
        "",
        "巡航段无回波比例高，因为 20° 下俯、4 m 量程的扇面在巡航高度上大部分方向既触不到"
        "地面也触不到墙。降落段高度降低后无回波下降、有效返回上升，但越界比例同步升高："
        "机体贴近地面时下俯射线在极近距离触地，低于 0.02 m 下限被判无效。"
        "黑障像素仅在 `blackout` 场景非零，两个窗口均非零，说明窗口内相对时间已实际执行。",
        "",
        "对“有效且未被机器人遮挡”的返回，实测深度减真实几何深度的分布（3 个种子均值）：",
        "",
        "| 窗口 | 场景 | 均值 m | 标准差 m | P50 m | P95 m | 绝对最大 m |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in terrain:
        lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
    lines += [
        "",
        "ideal 与 occluders 误差恒为 0，说明零噪声下测量等于几何深度；nominal 与 adverse 的"
        "标准差与剖面一致。均值接近 0 而单边最大可达 0.3 m 量级，说明误差以对称白噪声为主，"
        "极端值来自帧公共项与设备固定项。",
        "",
    ]

    lines += ["## 通信结果", ""]
    lines += [
        "每个 (窗口, 场景, 通信条件) 为 3 个种子 × 2 个融合模式的均值。"
        "`uwb 调用` 为单次运行的调用次数，`主要拒绝原因` 为 6 次运行的求和。",
        "",
        "| 窗口 | 场景 | 通信 | 调用/次 | 接受/次 | 接受率 % | 主要拒绝原因 |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in uwb:
        lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
    lines += [
        "",
        "`off` 条件不调用 `fuseUwb`，接受计数恒为 0。`intermittent` 的调用数低于 `on`，"
        "因为 30% 丢包作用于全部 12 条有向链路，0 号机链路断链只覆盖窗口内相对 8–16 s。"
        "两种条件下的量测本身完全相同，只有丢包判定不同。"
        "拒绝原因中 `independent_map_preferred` 占绝对多数，即本地地图解完整时估计器优先保留"
        "独立定位；只有 `blackout` transit 的接受率明显升高，因为 0 号机黑障期间链路对端"
        "失去结构解，门控不再拦下更新。",
        "",
    ]

    lines += ["## 精度结果", ""]
    lines += [
        "按种子配对的 RMSE（on − off，负值表示开启通信更好）与有效性；括号内为逐种子差值。",
        "",
        "| 窗口 | 场景 | 融合 | RMSE off m | RMSE on m | RMSE int m | Δ(on−off) m | Δ(int−off) m "
        "| 有效 off | 有效 on | 最长失效 off s | 最长失效 on s |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in precision:
        lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
    lines += [
        "",
        "两组的差别来自光流是否参与。ToF+IMU+高度辅助组在多个工况下无法从固定初值偏移收敛："
        "`fuseTof` 的单帧 XY 修正受 `terrain_max_translation_update_m = 0.15` 信任域约束，"
        "0.1 m 的固定初值偏移叠加姿态/速度误差后时常越界，被 `terrain_update_trust_region` 拒绝；"
        "`bounded_recovery` 取默认 `false`，因此没有多帧一致的分步恢复。"
        "ToF+IMU+高度辅助+光流组在全部单元格上有效比例为 1.000，因为光流持续提供 XY 约束；"
        "代价是 `xy_valid` 不再反映地图解是否成立。",
        "",
        "其余质量指标（3 种子均值；仅列出平均单点最大误差不低于 0.5 m 的单元格）：",
        "",
        "| 窗口 | 场景 | 融合 | 通信 | P95 m | 最大 m | 大误差仍有效比例 | 共同漂移 RMSE m | 机间相对 RMSE m |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in quality:
        lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
    lines += [
        "",
        "开启通信在收敛失败的工况上同时压低 P95、最大值、共同漂移和机间相对误差；"
        "在光流组则整体抬高这几项。发散样本与分位数同时报告，中位数不能代表它们。",
        "",
    ]

    lines += ["## 局限", ""]
    for index, item in enumerate(raw["limitations"], 1):
        lines.append(f"{index}. {item}。")
    extra = [
        "`fuseTof` 以 `bounded_recovery = false` 调用；生产 runner 只在 "
        "`LAND_ALL`/`RETURN_ALL`、近地、低速且开启 `bounded_landing_relocalization` 时传入 `true`。"
        "ToF+IMU+高度辅助组的门控不收敛是该配置下的实际结果，不代表启用分步恢复后的表现。",
        "重复单位是独立种子（3 个），不是帧；同一运行内的帧高度相关，配对差值按种子配对给出。",
        "轨迹来自单次真实运行，窗口为 [7, 31] s 与 [90, 100] s；结论限于该轨迹与这四个出生位置。",
        "`intermittent` 的 8–16 s 断链是窗口内相对秒；对 10 s 的降落窗只覆盖 8–10 s。",
        "未纳入 `scenarios.json` 中托盘平台的 `pressure_robots`；它们位于非比赛站位，"
        "与正式比赛工况不符。",
        "`evaluation_start_s=3.0` 为绝对世界秒，两个窗口起点均晚于它，未裁剪样本；"
        "评分覆盖整个窗口。",
    ]
    for offset, item in enumerate(extra, len(raw["limitations"]) + 1):
        lines.append(f"{offset}. {item}")
    lines += [""]

    lines += ["## 数据 manifest", ""]
    sizes = {
        "results/localization-study.json": (data.root / RESULTS_COPY).stat().st_size
        if (data.root / RESULTS_COPY).is_file()
        else None,
        "build/research-20261023/localization-transit.json": (data.root / BUILD_JSON).stat().st_size
        if (data.root / BUILD_JSON).is_file()
        else None,
        "build/research-20261023/localization-transit.trace.jsonl": (data.root / BUILD_TRACE).stat().st_size
        if (data.root / BUILD_TRACE).is_file()
        else None,
    }
    lines += [
        "| 文件 | 大小 | 内容 |",
        "| --- | --- | --- |",
        f"| `docs/research-20261023/results/localization-study.json` | "
        f"{sizes['results/localization-study.json']} B | 全部结构化结果（入库副本，报告与图表优先引用） |",
        f"| `build/research-20261023/localization-transit.json` | "
        f"{sizes['build/research-20261023/localization-transit.json']} B | 同内容的原始产物（未入库） |",
        f"| `build/research-20261023/localization-transit.trace.jsonl` | "
        f"{sizes['build/research-20261023/localization-transit.trace.jsonl']} B | "
        "每个运行每 0.1 s 的估计、真值、误差与标志（本地保留，不入库） |",
        "| `docs/research-20261023/localization-manifest.json` | 见文件 | 机器可读清单（含结果文件 SHA256） |",
        "| `simulation/research/scenarios.json` | 6470 B | 共享场景、剖面与机器人定义（A 提供，只读） |",
        "| `simulation/research/tof_error_model.hpp` | 13636 B | 共享 ToF 误差模型（A 提供，只读） |",
        "",
        "`localization-transit.json` 顶层字段：",
        "",
        "| 字段 | 说明 |",
        "| --- | --- |",
        "| `schema` | 固定为 1 |",
        "| `terrain` / `trajectory` / `windows` | 地图、轨迹与两个窗口的起止、评分起点、是否被记录末尾裁剪 |",
        "| `rates_hz` / `sensor_noise` / `tof_geometry` / `tof_error_model` | 采样率、噪声参数、ToF 外参与共享模型来源 |",
        "| `profiles` / `scenarios` / `scenarios_source` | 三档剖面、六个场景与配置来源，含 `used_builtin_defaults` |",
        "| `communication_modes` / `fusion_modes` | 三个通信条件与两个融合模式的定义 |",
        "| `initialization` | 固定初值偏移、协方差与通信延迟 |",
        "| `limitations` | 本文“局限”一节的机器可读副本 |",
        "| `input_diagnostics` / `tof_timing` / `vehicle0_tof_blackout_s` | 各窗口的 ToF 帧数、黑障帧数、"
        "断链链路数与几何时间偏差，以及黑障的窗口内相对区间 |",
        "| `sensor_model` | 每个 (窗口, 场景, 种子) 的射线统计与误差分布 |",
        "| `runs` | 每个 (窗口, 场景, 种子, 通信, 融合) 的精度与计数指标 |",
        "| `paired_by_seed` | 按种子配对的通信对比 |",
        "",
        "`runs[]` 的关键字段：`xy_rmse_m`、`xy_p50_m`、`xy_p95_m`、`max_xy_error_m`、"
        "`xy_valid_fraction`、`xy_structural_fraction`、`xy_peer_fraction`、`false_valid_fraction`、"
        "`common_drift_rmse_m`、`pair_relative_rmse_m`、`tof_calls`、`tof_accepted`、`uwb_calls`、"
        "`uwb_accepted`、`uwb_rejections`（按原因计数）、`collaboration_evidence`、`input_checksum`、"
        "`vehicles[]`。`false_valid_fraction` 为误差大于 0.1 m 且 `xy_valid` 的样本占全部样本的比例，"
        "分母是全部样本而非有效样本。",
        "",
        "`sensor_model[]` 的关键字段：`rays`、`robot_occluded_rays`、`robot_occluded_fraction`、"
        "`no_return`、`dropped`、`out_of_range`、`vehicle0_blackout`、`valid_returns`、"
        "`blackout_frames`、`tof_frames`、`uwb_outage_links`、`tof_geometry_time_offset_max_s`、"
        "`terrain_error_mean_m`、`terrain_error_std_m`、`terrain_error_p50_m`、`terrain_error_p95_m`、"
        "`terrain_error_absmax_m`。",
        "",
        "trace 每行一个 (运行, 车辆) 样本：`w` 窗口、`s` 场景、`k` 种子、`c` 通信、`f` 融合、"
        "`t` 秒、`v` 车辆、`ex/ey/ez` 估计、`tx/ty` 真值、`e` XY 误差、`xyv/stv/pvv` 有效性标志、"
        "`m` 定位模式。仅评分窗内每 0.1 s 输出。",
        "",
        "复现命令（在仓库根目录，WSL 内 g++ 11.4 / cmake / ninja）：",
        "",
        "```sh",
        "cmake -S simulation/research -B simulation/research/build -G Ninja \\",
        "  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++",
        "cmake --build simulation/research/build -j",
        "./simulation/research/build/localization_study \\",
        f"  --terrain {raw['terrain']['path']} \\",
        f"  --trajectory {raw['trajectory']['path']} \\",
        f"  --scenarios {raw['scenarios_source']['path']} \\",
        "  --output build/research-20261023/localization-transit.json \\",
        "  --trace build/research-20261023/localization-transit.trace.jsonl \\",
        f"  --start {transit['start_s']:.0f} --seconds {transit['seconds']:.0f} "
        f"--eval-start {transit['evaluation_start_s']:.0f} \\",
        f"  --landing-start {landing['start_s']:.0f} --landing-seconds {landing['seconds']:.0f} \\",
        "  --seeds 2027,4099,6151 --jobs 8",
        "```",
        "",
        "契约测试：`python -m pytest simulation/research/test_localization_study.py`，"
        "覆盖组合完整性、指纹跨模式一致、`off` 条件零 UWB 调用、协同结论需有接受更新、"
        "传感器统计字段、曝光时刻几何一致性与 trace 时间戳单调性。",
        "",
    ]
    return "\n".join(lines)


def manifest(data: Data, findings_text: str) -> dict:
    raw = data.raw
    root = data.root
    artifacts = []

    def add(path: Path, role: str, extra=None):
        entry = {"path": path.as_posix(), "role": role}
        resolved = root / path
        if resolved.is_file():
            entry["bytes"] = resolved.stat().st_size
            entry["sha256"] = sha256(resolved)
        if extra:
            entry.update(extra)
        artifacts.append(entry)

    add(Path("docs/research-20261023/results/localization-study.json"), "结构化结果（入库副本）")
    add(Path("build/research-20261023/localization-transit.json"), "结构化结果（原始产物，未入库）")
    add(
        Path("build/research-20261023/localization-transit.trace.jsonl"),
        "评分窗内每 0.1 s 的估计、真值、误差与标志（本地保留，不入库）",
        {"fields": ["w", "s", "k", "c", "f", "t", "v", "ex", "ey", "ez", "tx", "ty", "e", "xyv", "stv", "pvv", "m"]},
    )
    add(Path("simulation/research/scenarios.json"), "共享场景、剖面与机器人定义（只读输入）")
    add(Path("simulation/research/tof_error_model.hpp"), "共享 ToF 误差模型（只读输入）")
    add(Path(raw["trajectory"]["path"]), "真值轨迹输入（只读输入）")
    add(
        Path(raw["terrain"]["path"]),
        "静态地形网格输入（只读输入）",
        {"triangles_loaded": raw["terrain"]["triangles"]},
    )
    add(Path("docs/research-20261023/localization-findings.md"), "结果说明文档")

    return {
        "schema": 1,
        "producer": "simulation/research/localization_study.cpp",
        "generator_command": (
            "./simulation/research/build/localization_study "
            f"--terrain {raw['terrain']['path']} "
            f"--trajectory {raw['trajectory']['path']} "
            f"--scenarios {raw['scenarios_source']['path']} "
            "--output build/research-20261023/localization-transit.json "
            "--trace build/research-20261023/localization-transit.trace.jsonl "
            "--start 7 --seconds 24 --eval-start 3 --landing-start 90 --landing-seconds 10 "
            "--seeds 2027,4099,6151 --jobs 8"
        ),
        "revision_note": "含 2026-10-24 的 ToF 曝光几何与窗口内相对时间修正；修正前产物见 build/research-20261023/pre-fix-20261023/",
        "artifacts": artifacts,
        "design": {
            "windows": raw["windows"],
            "scenarios": [entry["name"] for entry in raw["scenarios"]],
            "seeds": sorted({row["seed"] for row in data.runs}),
            "communication_modes": sorted({row["comm"] for row in data.runs}),
            "fusion_modes": sorted({row["fusion"] for row in data.runs}),
            "runs_per_window": len(data.runs) // len(WINDOW_ORDER),
            "runs_total": len(data.runs),
            "sensor_model_entries": len(data.sensor),
            "paired_by_seed_entries": len(raw.get("paired_by_seed") or []),
            "fingerprint_unique_per_window_scenario_seed": True,
            "evaluation_start_is_absolute": True,
            "input_diagnostics": raw["input_diagnostics"],
            "tof_timing": raw["tof_timing"],
        },
        "run_fields": {
            "xy_rmse_m": "评分窗内全部样本的世界 XY RMSE，单位 m",
            "xy_p50_m": "XY 误差中位数，单位 m",
            "xy_p95_m": "XY 误差 P95，单位 m",
            "max_xy_error_m": "XY 误差最大值，单位 m",
            "xy_valid_fraction": "xy_valid 样本占全部样本的比例",
            "xy_structural_fraction": "xy_structural_valid 样本占全部样本的比例",
            "xy_peer_fraction": "xy_peer_valid 样本占全部样本的比例",
            "false_valid_fraction": "误差大于 0.1 m 且 xy_valid 的样本占全部样本的比例",
            "common_drift_rmse_m": "四机误差均值的 RMSE，单位 m",
            "pair_relative_rmse_m": "机间距离误差的 RMSE，单位 m",
            "tof_calls": "fuseTof 调用次数",
            "tof_accepted": "fuseTof 接受次数",
            "uwb_calls": "fuseUwb 调用次数；off 条件恒为 0",
            "uwb_accepted": "fuseUwb 接受次数",
            "uwb_rejections": "按 FusionReport.reason 计数的拒绝次数",
            "collaboration_evidence": "accepted_updates 或 no_accepted_updates",
            "input_checksum": "同一 (窗口, 场景, 种子) 下跨通信与融合模式一致的 FNV-1a 指纹",
            "vehicles": "逐机的 rmse、p50、p95、max、有效比例、结构比例、最长失效秒数、初值偏移",
        },
        "sensor_model_fields": {
            "rays": "该 (窗口, 场景, 种子) 的 ToF 射线总数",
            "robot_occluded_rays": "被机器人 AABB 挡在真实表面前方的射线数",
            "robot_occluded_fraction": "遮挡射线占全部射线的比例",
            "no_return": "量程内无回波、判为无效的像素数",
            "dropped": "被丢弃概率判为无效的像素数",
            "out_of_range": "加噪后越出量程、判为无效的像素数",
            "vehicle0_blackout": "0 号机 ToF 黑障期间强制无效的像素数",
            "blackout_frames": "窗口内 0 号机处于黑障的 ToF 帧数",
            "tof_frames": "窗口内 ToF 帧总数",
            "uwb_outage_links": "窗口内处于定时断链的队友链路次数",
            "tof_geometry_time_offset_max_s": "ToF 帧时间戳与射线几何取样时刻的最大偏差",
            "valid_returns": "有效返回像素数",
            "terrain_error_*": "有效且未被遮挡的返回减真实几何深度的分布，单位 m",
        },
        "paired_fields": {
            "xy_rmse_on_m": "开启通信的 RMSE",
            "xy_rmse_off_m": "关闭通信的 RMSE",
            "xy_rmse_intermittent_m": "间歇通信的 RMSE",
            "delta_rmse_on_minus_off_m": "按种子配对的 on 减 off 差值",
            "delta_rmse_intermittent_minus_off_m": "按种子配对的 intermittent 减 off 差值",
            "delta_valid_on_minus_off": "按种子配对的有效比例差值",
            "uwb_accepted_on": "开启通信时接受的队友更新数",
            "collaboration_evidence_on": "该次运行是否具备协同证据",
        },
        "repetition_unit": "独立种子（3 个）；同一运行内的帧不作为独立重复",
        "limitations": raw["limitations"],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--check", action="store_true", help="只校验输入存在，不写文件")
    args = parser.parse_args()
    root = args.repo_root.resolve()
    data = Data(root)
    text = markdown(data)
    if args.check:
        print(
            f"定位结果：{data.path}，{len(data.runs)} 条运行，"
            f"{len(data.sensor)} 条传感器记录，发散 {divergence_count(data)} 条"
        )
        return 0
    write_text_lf(root / FINDINGS, text)
    print(f"Markdown：{root / FINDINGS}")
    payload = manifest(data, text)
    write_text_lf(root / MANIFEST, json.dumps(payload, ensure_ascii=False, indent=2) + "\n")
    print(f"清单：{root / MANIFEST}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
