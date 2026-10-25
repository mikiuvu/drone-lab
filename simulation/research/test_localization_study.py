"""localization_study 输出的契约测试。

输入由环境变量 LOCALIZATION_STUDY_RESULT 指定，缺省为 build/localization-study.json
（当前非日期报告路径）；trace 由 LOCALIZATION_STUDY_TRACE 指定，缺省取同名 .trace.jsonl。
显式路径缺失时判失败，缺省路径缺失时跳过并提示；不读取历史归档 build/research-20261023/**。
覆盖矩阵、种子与黑障预期都按本次结果的 metadata 与已声明维度推导。
"""

import json
import math
import os
from collections import defaultdict
from itertools import product

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_RESULT = os.path.join(REPO_ROOT, "build", "localization-study.json")
RESULT_PATH = os.environ.get("LOCALIZATION_STUDY_RESULT") or DEFAULT_RESULT
EXPLICIT_RESULT = "LOCALIZATION_STUDY_RESULT" in os.environ

SCENARIOS = ("ideal", "noise", "occluders", "combined", "adverse", "blackout")
FUSION_MODES = ("tof_imu_height", "tof_flow_imu_height")
PROFILE_FIELDS = (
    "noise_std_m",
    "range_sigma_per_m",
    "bias_bound_m",
    "scale_bound",
    "frame_bias_std_m",
    "drop_probability",
)
RUN_KEYS = (
    "window",
    "scenario",
    "profile",
    "seed",
    "fusion",
    "samples",
    "xy_rmse_m",
    "xy_p50_m",
    "xy_p95_m",
    "max_xy_error_m",
    "xy_valid_fraction",
    "xy_structural_fraction",
    "false_valid_fraction",
    "common_drift_rmse_m",
    "pair_relative_rmse_m",
    "tof_calls",
    "tof_accepted",
    "input_checksum",
    "vehicles",
)
SENSOR_MODEL_KEYS = (
    "window",
    "scenario",
    "rays",
    "robot_occluded_rays",
    "robot_occluded_fraction",
    "no_return",
    "dropped",
    "out_of_range",
    "valid_returns",
    "tof_frames",
    "blackout_frames",
    "tof_geometry_time_offset_max_s",
)
REMOVED_TOP_LEVEL = ("communication_modes", "paired_by_seed")
REMOVED_RUN_KEYS = ("comm", "collaboration_evidence", "uwb_calls", "uwb_accepted", "uwb_rejections")
REMOVED_SENSOR_KEYS = ("uwb_outage_links",)
TOP_LEVEL_SECTIONS = (
    "schema",
    "generator",
    "terrain",
    "trajectory",
    "windows",
    "rates_hz",
    "profiles",
    "scenarios",
    "fusion_modes",
    "sensor_noise",
    "tof_error_model",
    "initialization",
    "limitations",
    "sensor_model",
    "input_diagnostics",
    "runs",
)


def resolve_trace_path():
    explicit = os.environ.get("LOCALIZATION_STUDY_TRACE")
    if explicit:
        return explicit
    stem = os.path.splitext(RESULT_PATH)[0]
    for candidate in (stem + ".trace.jsonl", RESULT_PATH + ".trace.jsonl"):
        if os.path.exists(candidate):
            return candidate
    return stem + ".trace.jsonl"


def _window_covers_blackout(window):
    effective = window["vehicle0_blackout_effective_s"]
    return effective["end_s"] > effective["start_s"] + 1e-9


@pytest.fixture(scope="module")
def result():
    if not os.path.exists(RESULT_PATH):
        message = f"missing study output {RESULT_PATH}"
        if EXPLICIT_RESULT:
            pytest.fail(f"{message}; LOCALIZATION_STUDY_RESULT 指向的产物不存在")
        pytest.skip(f"{message}; 用 LOCALIZATION_STUDY_RESULT 指定新鲜产物（不读取历史归档）")
    with open(RESULT_PATH, encoding="utf-8") as handle:
        return json.load(handle)


def test_top_level_sections(result):
    for key in TOP_LEVEL_SECTIONS:
        assert key in result, f"missing section {key}"
    assert result["schema"] == 1
    assert result["limitations"], "limitations must be documented"


def test_removed_uwb_and_comm_schema_is_absent(result):
    """UWB 与通信轴已删除；旧 schema 的段与字段不得回归。"""
    for key in REMOVED_TOP_LEVEL:
        assert key not in result, f"removed section {key} is back"
    for run in result["runs"]:
        for key in REMOVED_RUN_KEYS:
            assert key not in run, f"removed run field {key} is back"
    for entry in result["sensor_model"]:
        for key in REMOVED_SENSOR_KEYS:
            assert key not in entry, f"removed sensor field {key} is back"
    for entry in result["input_diagnostics"]:
        for key in REMOVED_SENSOR_KEYS:
            assert key not in entry, f"removed diagnostic field {key} is back"


def test_declared_scenarios_profiles_and_fusion_modes(result):
    names = [scenario["name"] for scenario in result["scenarios"]]
    assert sorted(names) == sorted(SCENARIOS), names
    assert set(result["fusion_modes"]) == set(FUSION_MODES)
    for profile in ("ideal", "nominal", "adverse"):
        fields = result["profiles"][profile]
        for field in PROFILE_FIELDS:
            assert field in fields, f"profile {profile} missing {field}"


def test_run_matrix_covers_declared_axes(result):
    windows = [window["name"] for window in result["windows"]]
    scenarios = [scenario["name"] for scenario in result["scenarios"]]
    fusions = sorted(result["fusion_modes"])
    seeds = sorted({run["seed"] for run in result["runs"]})
    expected = set(product(windows, scenarios, seeds, fusions))
    seen = {
        (run["window"], run["scenario"], run["seed"], run["fusion"])
        for run in result["runs"]
    }
    assert seen == expected, (
        f"missing {sorted(expected - seen)}; extra {sorted(seen - expected)}"
    )
    assert len(result["runs"]) == len(expected), "duplicate run combinations"


def test_run_fields_and_ranges(result):
    for run in result["runs"]:
        for key in RUN_KEYS:
            assert key in run, f"{run.get('scenario')} missing {key}"
        assert run["samples"] > 0
        for key in ("xy_valid_fraction", "xy_structural_fraction", "false_valid_fraction"):
            assert 0.0 <= run[key] <= 1.0, f"{key} out of range"
        assert run["xy_p50_m"] <= run["xy_p95_m"] <= run["max_xy_error_m"] + 1e-9
        assert len(run["vehicles"]) == 4
        for vehicle in run["vehicles"]:
            assert vehicle["init_offset_m"] == pytest.approx(0.1, abs=1e-6)


def test_checksum_is_shared_across_fusion_modes(result):
    fingerprints = defaultdict(set)
    for run in result["runs"]:
        key = (run["window"], run["scenario"], run["seed"])
        fingerprints[key].add(run["input_checksum"])
    for key, values in fingerprints.items():
        assert len(values) == 1, f"fingerprint differs across fusion modes for {key}: {values}"


def test_sensor_model_reports_tof_noise_and_occlusion(result):
    assert result["sensor_model"], "sensor_model must not be empty"
    for entry in result["sensor_model"]:
        for key in SENSOR_MODEL_KEYS:
            assert key in entry, f"sensor_model missing {key}"
        assert entry["rays"] > 0
        assert entry["robot_occluded_rays"] <= entry["rays"]
        assert 0 <= entry["valid_returns"] <= entry["rays"]
        for key in ("no_return", "dropped", "out_of_range", "tof_frames"):
            assert entry[key] >= 0
        if "terrain_error_mean_m" in entry:
            for key in (
                "terrain_error_mean_m",
                "terrain_error_std_m",
                "terrain_error_p50_m",
                "terrain_error_p95_m",
                "terrain_error_absmax_m",
            ):
                assert math.isfinite(entry[key]), f"{key} not finite"
            assert entry["terrain_error_std_m"] >= 0
            assert entry["terrain_error_absmax_m"] >= 0
            assert entry["terrain_error_p50_m"] <= entry["terrain_error_p95_m"] + 1e-9
            assert entry["terrain_error_absmax_m"] >= entry["terrain_error_p95_m"] - 1e-9
    assert result["sensor_noise"], "sensor_noise must declare the shared noise model"
    assert "range_policy" in result["tof_error_model"]


def test_tof_geometry_is_sampled_at_the_exposure_stamp(result):
    """射线几何必须取帧曝光时刻，与帧时间戳一致；否则偏差可达一个 15 Hz 周期。"""
    for entry in result["sensor_model"]:
        assert entry["tof_frames"] > 0
        assert entry["tof_geometry_time_offset_max_s"] < 1e-6, entry[
            "tof_geometry_time_offset_max_s"
        ]
    for entry in result["input_diagnostics"]:
        assert entry["tof_geometry_time_offset_max_s"] < 1e-6
        assert entry["tof_frames"] > 0


def test_blackout_follows_declared_window_overlap(result):
    """黑障由已声明窗口与 vehicle0_tof_blackout 区间 [8,16) s 的相交决定，不写死窗长。"""
    windows = {window["name"]: window for window in result["windows"]}
    blackout_scenarios = {
        scenario["name"]
        for scenario in result["scenarios"]
        if scenario["vehicle0_tof_blackout"]
    }
    assert "blackout" in blackout_scenarios, "blackout scenario must declare vehicle0_tof_blackout"
    for entry in result["sensor_model"]:
        expected = entry["scenario"] in blackout_scenarios and _window_covers_blackout(
            windows[entry["window"]]
        )
        assert (entry["blackout_frames"] > 0) == expected, (
            f"{entry['window']}/{entry['scenario']}: blackout_frames={entry['blackout_frames']}"
        )
    diagnostics = {entry["window"]: entry for entry in result["input_diagnostics"]}
    for name, window in windows.items():
        expected = _window_covers_blackout(window)
        assert (diagnostics[name]["blackout_frames"] > 0) == expected, name


def test_blackout_scenario_differs_from_combined_when_window_covers_it(result):
    """窗口覆盖黑障区间时，黑障场景的输入指纹不能等于叠加场景。"""
    windows = {window["name"]: window for window in result["windows"]}
    checksums = {
        (entry["window"], entry["scenario"], entry["seed"]): entry["input_checksum"]
        for entry in result["sensor_model"]
    }
    seeds = sorted({key[2] for key in checksums})
    comparisons = 0
    for name, window in windows.items():
        if not _window_covers_blackout(window):
            continue
        for seed in seeds:
            blackout = checksums.get((name, "blackout", seed))
            combined = checksums.get((name, "combined", seed))
            if blackout is None or combined is None:
                continue
            comparisons += 1
            assert blackout != combined, f"{name}/{seed}: blackout equals combined"
    assert comparisons > 0, "no declared window covers the blackout interval"


def test_trace_timestamps_increase(result):
    trace_path = resolve_trace_path()
    if not os.path.exists(trace_path):
        if os.environ.get("LOCALIZATION_STUDY_TRACE"):
            pytest.fail(f"LOCALIZATION_STUDY_TRACE 指向的 trace 不存在: {trace_path}")
        pytest.skip(f"missing trace {trace_path}; set LOCALIZATION_STUDY_TRACE")
    windows = {window["name"] for window in result["windows"]}
    scenarios = {scenario["name"] for scenario in result["scenarios"]}
    last = {}
    with open(trace_path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            record = json.loads(line)
            assert "c" not in record, "trace comm column is back"
            assert record["w"] in windows, record["w"]
            assert record["s"] in scenarios, record["s"]
            assert record["f"] in FUSION_MODES, record["f"]
            key = (record["w"], record["s"], record["k"], record["f"], record["v"])
            previous = last.get(key)
            if previous is not None:
                assert record["t"] > previous, f"non-increasing trace time for {key}"
            last[key] = record["t"]
    assert last, "trace must contain samples"
