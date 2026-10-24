"""board_localization_replay 的时间窗/车辆选择、量测文件与指纹契约测试。

只使用主机侧构建产物 simulation/research/build/board_localization_replay 与
simulation/research/build/terrain_compact_tool；任一缺失时整体跳过。
测试在本次运行的临时目录里自建小地形与合成轨迹，不依赖板卡或完整 2027 地图。
"""

import json
import struct
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
BUILD_DIR = REPO_ROOT / "simulation" / "research" / "build"
REPLAY_BINARY = BUILD_DIR / "board_localization_replay"
COMPACT_TOOL = BUILD_DIR / "terrain_compact_tool"

TOF_HZ = 5.0
EVAL_START = 0.5
SECONDS = 2.0
START = 1.0
LOOP_STEP_S = 0.01
DIFFERENCING_HALF_S = 0.05


def fnv1a64(data):
    """标准 FNV-1a 64 位：offset basis 14695981039346656037，prime 1099511628211。"""
    digest = 14695981039346656037
    for byte in data:
        digest ^= byte
        digest = (digest * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return digest


def fingerprint_stream(frames):
    """按 board_localization_replay 的消费顺序拼出指纹字节流（小端 8 字节）。"""
    chunks = []
    for frame in frames:
        chunks.append(struct.pack("<Q", frame["i"]))
        chunks.append(struct.pack("<Q", frame["vehicle"]))
        chunks.append(struct.pack("<Q", frame["sensor"]))
        chunks.append(struct.pack("<Q", frame["sim_time_us"]))
        for flag, depth in zip(frame["valid"], frame["distance_m"]):
            chunks.append(struct.pack("<Q", flag))
            chunks.append(struct.pack("<d", depth))
    return b"".join(chunks)


def write_trajectory(path, spans):
    """spans: {vehicle: (t_min_s, t_max_s)}；100 Hz 采样并保证最后一个样本恰在 t_max。"""
    records = []
    for vehicle, (t_min, t_max) in spans.items():
        times = []
        index = 0
        while True:
            t_s = t_min + index * LOOP_STEP_S
            if t_s >= t_max - 1e-9:
                break
            times.append(t_s)
            index += 1
        times.append(t_max)
        for t_s in times:
            records.append(json.dumps({
                "kind": "truth_evaluation_only",
                "vehicle": vehicle,
                "sim_time_us": int(round(t_s * 1e6)),
                "x_m": 0.05 * t_s,
                "y_m": 0.0,
                "z_m": 0.5,
                "yaw_rad": 0.0,
                "landed": False,
            }))
    path.write_text("\n".join(records) + "\n", encoding="utf-8")


def write_raw_floor(path, half=20.0):
    """两块三角形组成的水平地面，法向朝上。"""
    vertices = [
        (-half, -half, 0.0), (half, -half, 0.0), (half, half, 0.0),
        (-half, -half, 0.0), (half, half, 0.0), (-half, half, 0.0),
    ]
    path.write_bytes(b"".join(struct.pack("<3f", *vertex) for vertex in vertices))


def run_replay(tiny_map, output, trajectory, extra=()):
    if not REPLAY_BINARY.is_file():
        pytest.skip("missing host build: " + str(REPLAY_BINARY))
    command = [
        str(REPLAY_BINARY),
        "--map", str(tiny_map),
        "--trajectory", str(trajectory),
        "--output", str(output),
        "--start", str(START),
        "--seconds", str(SECONDS),
        "--eval-start", str(EVAL_START),
        "--tof-hz", str(TOF_HZ),
        *extra,
    ]
    return subprocess.run(command, capture_output=True, text=True)


@pytest.fixture(scope="module")
def tiny_map(tmp_path_factory):
    if not COMPACT_TOOL.is_file():
        pytest.skip("missing host build: " + str(COMPACT_TOOL))
    directory = tmp_path_factory.mktemp("tiny-map")
    raw = directory / "floor.f32"
    compact = directory / "floor.rmtmap"
    write_raw_floor(raw)
    subprocess.run([str(COMPACT_TOOL), "export", str(raw), str(compact)],
                   check=True, capture_output=True)
    return compact


@pytest.fixture(scope="module")
def work_dir(tmp_path_factory):
    """本次运行的独立临时目录，不复用任何历史输入或结果。"""
    return tmp_path_factory.mktemp("replay")


@pytest.fixture(scope="module")
def hover_trajectory(work_dir):
    path = work_dir / "hover.jsonl"
    write_trajectory(path, {0: (0.0, 25.0)})
    return path


@pytest.fixture(scope="module")
def emitted(tiny_map, work_dir, hover_trajectory):
    """一次合成运行，产出量测文件与结果，供多个测试共享。"""
    frames = work_dir / "hover.frames.jsonl"
    result = work_dir / "hover.emit.json"
    completed = run_replay(tiny_map, result, hover_trajectory,
                           ("--vehicles", "1", "--emit-measurements", str(frames)))
    assert completed.returncode == 0, completed.stderr
    return {"frames": frames, "result": result}


def test_fnv1a64_known_vectors():
    assert fnv1a64(b"") == 0xCBF29CE484222325
    assert fnv1a64(b"a") == 0xAF63DC4C8601EC8C
    assert fnv1a64(b"foobar") == 0x85944171F73967E8


def test_measurement_fingerprint_is_reproducible_from_file(emitted):
    """文件里的量测值必须能独立复算出二进制报告的 ToF 指纹。"""
    payload = json.loads(emitted["result"].read_text(encoding="utf-8"))
    assert payload["schema"] == 2
    assert payload["measurement"]["kind"] == "synthesized"
    assert payload["measurement"]["carries"] == "tof_only"

    lines = [line for line in emitted["frames"].read_text(encoding="utf-8").splitlines() if line]
    header = json.loads(lines[0])
    assert header["kind"] == "board_measurements"
    assert header["schema"] == 1
    records = [json.loads(line) for line in lines[1:]]
    assert len(records) == payload["measurement"]["frames"]
    expected = "{:016x}".format(fnv1a64(fingerprint_stream(records)))
    assert payload["measurement"]["tof_fingerprint_fnv1a64"] == expected
    assert payload["tof"]["order_violations"] == 0


def test_measurement_file_replays_identically(tiny_map, work_dir, hover_trajectory, emitted):
    """同一量测文件重放必须与合成运行给出相同的估计结果与相同指纹。"""
    synthesized = json.loads(emitted["result"].read_text(encoding="utf-8"))
    replay_path = work_dir / "hover.consume.json"
    completed = run_replay(tiny_map, replay_path, hover_trajectory,
                           ("--vehicles", "1", "--measurements", str(emitted["frames"])))
    assert completed.returncode == 0, completed.stderr
    replay = json.loads(replay_path.read_text(encoding="utf-8"))
    assert replay["measurement"]["kind"] == "file"

    for key in ("xy_rmse_m", "max_xy_error_m", "xy_valid_fraction", "samples"):
        assert replay[key] == synthesized[key], key
    assert replay["vehicles"] == synthesized["vehicles"]
    assert replay["window"] == synthesized["window"]
    assert replay["trajectory"] == synthesized["trajectory"]
    for key in ("frames", "fused_accepted", "cells", "cells_valid", "order_violations"):
        assert replay["tof"][key] == synthesized["tof"][key], key
    assert replay["tof"]["cells"] == replay["tof"]["frames"] * 64
    assert replay["tof"]["cells"] > 0
    assert replay["tof"]["cells_valid"] > 0
    for key in ("tof_fingerprint_fnv1a64", "input_fingerprint_fnv1a64"):
        assert replay["measurement"][key] == synthesized["measurement"][key], key


def test_selected_vehicle_ignores_other_spans(tiny_map, work_dir):
    """--vehicles 1 只校验车辆 0 的范围；车辆 1 的区间不同不应影响它。"""
    trajectory = work_dir / "split.jsonl"
    write_trajectory(trajectory, {0: (0.0, 25.0), 1: (100.0, 125.0)})
    output = work_dir / "split.v1.json"
    completed = run_replay(tiny_map, output, trajectory, ("--vehicles", "1"))
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(output.read_text(encoding="utf-8"))
    assert payload["window"]["start_s"] == START
    assert payload["trajectory"]["span_min_s"] == pytest.approx(0.0, abs=1e-9)
    assert payload["trajectory"]["span_max_s"] == pytest.approx(25.0, abs=1e-9)
    assert [row["vehicle"] for row in payload["trajectory"]["vehicles"]] == [0]

    # 选中车辆 1 后，同一窗口落在它的记录之外，必须失败而不是静默截断。
    rejected = run_replay(tiny_map, work_dir / "split.v2.json", trajectory, ("--vehicles", "2"))
    assert rejected.returncode != 0
    assert "vehicle 1" in rejected.stderr


def test_window_outside_span_is_rejected(tiny_map, work_dir, hover_trajectory):
    completed = run_replay(tiny_map, work_dir / "outside.json", hover_trajectory,
                           ("--vehicles", "1", "--start", "30", "--seconds", "2"))
    assert completed.returncode != 0
    assert "not covered by vehicle 0" in completed.stderr


def test_differencing_margin_is_required(tiny_map, work_dir):
    """窗口本身在范围内，但缺少 ±0.05 s 中心差分覆盖时必须失败。"""
    trajectory = work_dir / "edge.jsonl"
    write_trajectory(trajectory, {0: (5.0, 10.0)})
    completed = run_replay(tiny_map, work_dir / "edge.json", trajectory,
                           ("--vehicles", "1", "--start", "5", "--seconds", "5"))
    assert completed.returncode != 0
    assert "differencing margin" in completed.stderr
    assert "not covered by vehicle 0" in completed.stderr


def test_missing_selected_vehicle_records_rejected(tiny_map, work_dir, hover_trajectory):
    completed = run_replay(tiny_map, work_dir / "missing.json", hover_trajectory, ("--vehicles", "2"))
    assert completed.returncode != 0
    assert "too few samples for selected vehicle 1" in completed.stderr


def test_window_uses_actual_tick_horizon(tiny_map, work_dir):
    """seconds 不是 10 ms 整倍数时，校验上界必须按实际 tick 数而不是 seconds。"""
    seconds = 5.006
    steps = round(seconds / LOOP_STEP_S)                      # 501，实际跑到 start+5.01
    horizon = START + steps * LOOP_STEP_S + DIFFERENCING_HALF_S

    exact = work_dir / "horizon.exact.jsonl"
    write_trajectory(exact, {0: (START - DIFFERENCING_HALF_S, horizon)})
    accepted = run_replay(tiny_map, work_dir / "horizon.exact.json", exact,
                          ("--vehicles", "1", "--seconds", str(seconds)))
    assert accepted.returncode == 0, accepted.stderr

    short = work_dir / "horizon.short.jsonl"
    write_trajectory(short, {0: (START - DIFFERENCING_HALF_S, horizon - 0.001)})
    rejected = run_replay(tiny_map, work_dir / "horizon.short.json", short,
                          ("--vehicles", "1", "--seconds", str(seconds)))
    assert rejected.returncode != 0
    assert "not covered by vehicle 0" in rejected.stderr


def test_repeated_run_is_deterministic(tiny_map, work_dir, hover_trajectory):
    """重复运行必须给出逐位一致的量测与定位结果；计时与内存字段不参与比较。"""
    first = work_dir / "determinism.a.json"
    second = work_dir / "determinism.b.json"
    assert run_replay(tiny_map, first, hover_trajectory, ("--vehicles", "1")).returncode == 0
    assert run_replay(tiny_map, second, hover_trajectory, ("--vehicles", "1")).returncode == 0
    stable = ("schema", "generator", "input_model", "trajectory", "measurement",
              "window", "tof", "vehicles", "xy_rmse_m", "max_xy_error_m",
              "xy_valid_fraction", "samples")
    left = json.loads(first.read_text(encoding="utf-8"))
    right = json.loads(second.read_text(encoding="utf-8"))
    for key in stable:
        assert left[key] == right[key], key


def _bad_measurement_file(work_dir, emitted, mutate):
    lines = [line for line in emitted["frames"].read_text(encoding="utf-8").splitlines() if line]
    records = [json.loads(line) for line in lines[1:]]
    mutate(records)
    bad = work_dir / "bad.frames.jsonl"
    bad.write_text("\n".join([lines[0]] + [json.dumps(record) for record in records]) + "\n",
                   encoding="utf-8")
    return bad


def test_measurement_file_rejects_extra_frames(tiny_map, work_dir, hover_trajectory, emitted):
    bad = _bad_measurement_file(work_dir, emitted, lambda records: records.append(dict(records[-1])))
    completed = run_replay(tiny_map, work_dir / "bad.extra.json", hover_trajectory,
                           ("--vehicles", "1", "--measurements", str(bad)))
    assert completed.returncode != 0
    assert "more frames" in completed.stderr


def test_measurement_file_rejects_bad_valid_flag(tiny_map, work_dir, hover_trajectory, emitted):
    def mutate(records):
        for index, flag in enumerate(records[0]["valid"]):
            if flag == 1:
                records[0]["valid"][index] = 2
                return
        records[0]["valid"][0] = 2
    bad = _bad_measurement_file(work_dir, emitted, mutate)
    completed = run_replay(tiny_map, work_dir / "bad.flag.json", hover_trajectory,
                           ("--vehicles", "1", "--measurements", str(bad)))
    assert completed.returncode != 0
    assert "not 0 or 1" in completed.stderr


def test_measurement_file_rejects_out_of_range_depth(tiny_map, work_dir, hover_trajectory, emitted):
    def mutate(records):
        for index, flag in enumerate(records[0]["valid"]):
            if flag == 1:
                records[0]["distance_m"][index] = 99.0
                return
    bad = _bad_measurement_file(work_dir, emitted, mutate)
    completed = run_replay(tiny_map, work_dir / "bad.depth.json", hover_trajectory,
                           ("--vehicles", "1", "--measurements", str(bad)))
    assert completed.returncode != 0
    assert "out-of-range valid depth" in completed.stderr
