"""显式 micro 模型目录选择的启动器校验；不启动 Gazebo、不编译、不飞行。"""

import importlib.util
import json
import os
import pathlib
import runpy
import shutil
import subprocess
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    "drone_model_dir_launcher", ROOT / "simulation" / "launch_linux.py"
)
LAUNCHER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCHER)

MODELS = LAUNCHER.ROOT / "models"
TRIAL = ROOT / "simulation" / "tests" / "bounded_trial.py"
TRIAL_PREFIX = [
    "python3",
    str(LAUNCHER.ROOT / "launch_linux.py"),
    "start",
    "--companions",
    "--fly",
    "--horizontal-tof",
    "--mission",
    "hover",
    "--vision-delay-ms",
    "0",
]


def expected_resource_path(model_root):
    return (
        str(model_root)
        + ":"
        + str(LAUNCHER.PX4 / "Tools/simulation/gz/models")
        + ":"
        + str(LAUNCHER.ROOT / "models" / "terrain")
    )


def make_variant(folder, count=4, pitch_down=0.25, hfov=0.5):
    folder.mkdir(parents=True)
    (folder / "drone_visual.stl").write_bytes(b"solid variant\n")
    contract = {
        "tof_origins_body_m": [[0.055, 0.0, 0.0]] * 3,
        "tof_yaw_rad": [0.0, 2.0943951023931953, -2.0943951023931953],
        "tof_pitch_down_rad": pitch_down,
        "tof_hfov_rad": hfov,
        "tof_vfov_rad": hfov,
    }
    (folder / "sensor_contract.json").write_text(
        json.dumps(contract), encoding="utf-8"
    )
    (folder / "px4_micro_reference.params").write_text(
        "param set MPC_THR_HOVER 0.5\n", encoding="utf-8"
    )
    for i in range(count):
        model = folder / ("micro_%d" % i)
        model.mkdir()
        (model / "model.sdf").write_text(
            '<sdf version="1.9"><model name="micro_%d"><link name="base_link">'
            '<visual name="mesh"><geometry><mesh><uri>../drone_visual.stl</uri>'
            "</mesh></geometry></visual></link></model></sdf>" % i,
            encoding="utf-8",
        )
        (model / "model.config").write_text(
            '<model><name>micro_%d</name><version>1</version></model>' % i,
            encoding="utf-8",
        )
    return folder


def snapshot(folder):
    return {
        str(path.relative_to(folder)): (path.stat().st_mtime_ns, path.read_bytes())
        for path in sorted(folder.rglob("*"))
        if path.is_file()
    }


def test_default_environment_keeps_generated_micro():
    env = LAUNCHER.environment()
    assert env["GZ_SIM_RESOURCE_PATH"] == expected_resource_path(
        MODELS / "generated_micro"
    )
    assert env["GZ_SIM_SYSTEM_PLUGIN_PATH"] == str(LAUNCHER.SENSORS)
    assert env["PATH"].startswith("/home/devcontainers/drone-sim/venv/bin:")


def test_horizontal_flag_keeps_horizontal_directory():
    env = LAUNCHER.environment("micro", True)
    assert env["GZ_SIM_RESOURCE_PATH"] == expected_resource_path(
        MODELS / "generated_micro_horizontal"
    )


def test_explicit_model_directory_replaces_only_resource_root(tmp_path):
    variant = make_variant(tmp_path / "variant")
    env = LAUNCHER.environment("micro", True, variant)
    assert env["GZ_SIM_RESOURCE_PATH"] == expected_resource_path(variant.resolve())
    assert env["GZ_SIM_SYSTEM_PLUGIN_PATH"] == str(LAUNCHER.SENSORS)
    assert env["PATH"].startswith("/home/devcontainers/drone-sim/venv/bin:")


def test_default_px4_reference_params_stay_generated_micro():
    default = LAUNCHER.px4_reference_params(MODELS / "generated_micro_horizontal", False)
    assert default == MODELS / "generated_micro" / "px4_micro_reference.params"


def test_explicit_px4_reference_params_come_from_the_same_directory(tmp_path):
    variant = make_variant(tmp_path / "variant")
    path = LAUNCHER.px4_reference_params(variant, True)
    assert path == variant / "px4_micro_reference.params"
    assert path.read_text(encoding="utf-8").strip()


def test_read_model_inputs_uses_contract_of_selected_directory(tmp_path):
    variant = make_variant(tmp_path / "variant", pitch_down=0.5, hfov=0.25)
    contract = LAUNCHER.read_model_inputs(variant, 4)
    assert contract["tof_pitch_down_rad"] == 0.5
    assert contract["tof_hfov_rad"] == 0.25


def test_read_model_inputs_leaves_selected_files_untouched(tmp_path):
    variant = make_variant(tmp_path / "variant")
    before = snapshot(variant)
    LAUNCHER.read_model_inputs(variant, 4)
    assert snapshot(variant) == before


@pytest.mark.parametrize(
    "removed",
    [
        "sensor_contract.json",
        "px4_micro_reference.params",
        "drone_visual.stl",
        "micro_0/model.sdf",
        "micro_3/model.config",
    ],
)
def test_read_model_inputs_rejects_missing_input(tmp_path, removed):
    variant = make_variant(tmp_path / "variant")
    (variant / removed).unlink()
    with pytest.raises(SystemExit) as error:
        LAUNCHER.read_model_inputs(variant, 4)
    assert removed.split("/")[-1] in str(error.value)


@pytest.mark.parametrize(
    "mutation, fragment",
    [
        ("contract-missing-key", "missing keys"),
        ("contract-broken-json", "unreadable input"),
        ("empty-params", "is empty"),
    ],
)
def test_read_model_inputs_rejects_broken_input(tmp_path, mutation, fragment):
    variant = make_variant(tmp_path / "variant")
    if mutation == "contract-missing-key":
        contract = json.loads(
            (variant / "sensor_contract.json").read_text(encoding="utf-8")
        )
        contract.pop("tof_yaw_rad")
        (variant / "sensor_contract.json").write_text(
            json.dumps(contract), encoding="utf-8"
        )
    elif mutation == "contract-broken-json":
        (variant / "sensor_contract.json").write_text("{", encoding="utf-8")
    else:
        (variant / "px4_micro_reference.params").write_text("", encoding="utf-8")
    with pytest.raises(SystemExit, match=fragment):
        LAUNCHER.read_model_inputs(variant, 4)


def test_model_dir_requires_micro_dynamics(monkeypatch, tmp_path):
    monkeypatch.setattr(
        sys,
        "argv",
        ["launch_linux.py", "start", "--dynamics", "x500", "--model-dir", str(tmp_path)],
    )
    with pytest.raises(SystemExit) as error:
        LAUNCHER.main()
    assert error.value.code == 2


def build_run_root(tmp_path):
    """在临时目录放入 main() 启动准备读取的已跟踪配置，并构建受控 micro 模型 fixture。"""
    root = tmp_path / "root"
    (root / "runtime").mkdir(parents=True)
    (root / "maps").mkdir()
    (root / "worlds").mkdir()
    shutil.copy2(ROOT / "simulation" / "config.json", root / "config.json")
    shutil.copy2(
        ROOT / "simulation" / "maps" / "calibration.json",
        root / "maps" / "calibration.json",
    )
    shutil.copy2(
        ROOT / "simulation" / "worlds" / "calibration.sdf",
        root / "worlds" / "calibration.sdf",
    )
    make_variant(root / "models" / "generated_micro")
    return root


def stub_build_artifacts(tmp_path, monkeypatch):
    """用占位文件替代 PX4 与网关产物，main() 只做存在性检查。"""
    px4 = tmp_path / "px4"
    for relative in (
        "build/px4_sitl_default/bin/px4",
        "build/px4_sitl_default/etc/init.d-posix/rcS",
    ):
        target = px4 / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(b"stub")
    sensors = tmp_path / "sensors"
    sensors.mkdir()
    (sensors / "sensor_gateway").write_bytes(b"stub")
    (sensors / "libpeer_height_system.so").write_bytes(b"stub")
    monkeypatch.setattr(LAUNCHER, "PX4", px4)
    monkeypatch.setattr(LAUNCHER, "SENSORS", sensors)


def run_startup(tmp_path, monkeypatch, argv, prepare=None, expect_exit=None):
    """执行真实 main() 启动准备，只替换进程创建与容器运行目录，不产生真实进程。"""
    root = build_run_root(tmp_path)
    if prepare is not None:
        prepare(root)
    container_runtime = tmp_path / "container-runtime"
    monkeypatch.setattr(LAUNCHER, "ROOT", root)
    monkeypatch.setattr(LAUNCHER, "ACTIVE", root / "runtime" / "manager.json")
    stub_build_artifacts(tmp_path, monkeypatch)

    def redirected_path(value):
        text = str(value)
        if text == "/home/devcontainers/drone-sim/runtime":
            return pathlib.Path(container_runtime)
        return pathlib.Path(text)

    monkeypatch.setattr(LAUNCHER, "Path", redirected_path)
    started = []

    def fake_start_one(name, args, env, run_dir, cwd=None):
        started.append(
            {
                "name": name,
                "pid": 900000 + len(started),
                "command": list(map(str, args)),
                "log": "",
                "start_ticks": "0",
            }
        )
        return started[-1]

    def fake_run(command, **kwargs):
        assert command[:2] == ["gz", "topic"], command
        world_file = next((root / "runtime").glob("run_*/world.sdf"))
        name = ET.parse(world_file).getroot().find("world").get("name")
        return SimpleNamespace(
            returncode=0, stdout=f"/world/{name}/clock\n".encode(), stderr=b""
        )

    monkeypatch.setattr(LAUNCHER, "start_one", fake_start_one)
    monkeypatch.setattr(LAUNCHER, "alive", lambda item: True)
    monkeypatch.setattr(subprocess, "run", fake_run)
    monkeypatch.setattr(
        sys,
        "argv",
        ["launch_linux.py", "start", "--map", str(root / "maps" / "calibration.json")]
        + argv,
    )
    if expect_exit is None:
        LAUNCHER.main()
    else:
        with pytest.raises(SystemExit) as error:
            LAUNCHER.main()
        assert expect_exit in str(error.value)
    run_dir = next((root / "runtime").glob("run_*"))
    return root, run_dir, container_runtime, started


def test_main_explicit_directory_prepares_run_without_writing_inputs(
    tmp_path, monkeypatch
):
    variant = make_variant(tmp_path / "variant", pitch_down=0.3, hfov=0.4)
    # micro_3 比 micro_0 旧：默认分支会刷新它，显式目录必须一个字节都不改。
    os.utime(variant / "micro_3" / "model.sdf", (1_500_000_000, 1_500_000_000))
    before = snapshot(variant)
    root, run_dir, container_runtime, started = run_startup(
        tmp_path, monkeypatch, ["--model-dir", str(variant)]
    )

    assert snapshot(variant) == before
    assert [item["name"] for item in started] == [
        "gazebo",
        "sensors",
        "px4_0",
        "px4_1",
        "px4_2",
        "px4_3",
    ]
    world = ET.parse(run_dir / "world.sdf").getroot().find("world")
    rays = world.find("plugin[@name='drone_sim::TofRayVisualizer']")
    assert float(rays.findtext("sensor_0_rpy").split()[1]) == pytest.approx(0.3)
    companion = json.loads(
        (run_dir / "companion_config.json").read_text(encoding="utf-8")
    )
    assert companion["companion"]["tof_mounts"][0]["pitch_down_rad"] == pytest.approx(0.3)
    manager = json.loads(
        (root / "runtime" / "manager.json").read_text(encoding="utf-8")
    )
    resource = manager["gazebo_environment"]["GZ_SIM_RESOURCE_PATH"]
    assert resource.startswith(str(variant.resolve()) + ":")
    hooks = (
        container_runtime / run_dir.name / "px4_0" / "hooks" / "px4-rc.params"
    ).read_text(encoding="utf-8")
    assert (variant / "px4_micro_reference.params").read_text(
        encoding="utf-8"
    ) in hooks


def test_main_default_directory_generates_missing_models(tmp_path, monkeypatch):
    def remove_micro_3(root):
        shutil.rmtree(root / "models" / "generated_micro" / "micro_3")

    root, run_dir, container_runtime, started = run_startup(
        tmp_path, monkeypatch, [], prepare=remove_micro_3
    )
    default_model = root / "models" / "generated_micro"
    generated = (default_model / "micro_3" / "model.sdf").read_text(encoding="utf-8")
    assert 'name="micro_3"' in generated
    assert "micro_0" not in generated
    config = (default_model / "micro_3" / "model.config").read_text(encoding="utf-8")
    assert "micro_3" in config
    assert [item["name"] for item in started] == [
        "gazebo",
        "sensors",
        "px4_0",
        "px4_1",
        "px4_2",
        "px4_3",
    ]
    hooks = (
        container_runtime / run_dir.name / "px4_0" / "hooks" / "px4-rc.params"
    ).read_text(encoding="utf-8")
    assert (default_model / "px4_micro_reference.params").read_text(
        encoding="utf-8"
    ) in hooks


@pytest.mark.parametrize(
    "filename, content, fragment",
    [
        ("sensor_contract.json", None, "missing inputs"),
        ("sensor_contract.json", "{", "unreadable input"),
        ("sensor_contract.json", '{"tof_origins_body_m": []}', "missing keys"),
        ("px4_micro_reference.params", "", "is empty"),
        ("micro_2/model.sdf", None, "missing inputs"),
    ],
)
def test_main_rejects_bad_input_before_any_process(
    tmp_path, monkeypatch, filename, content, fragment
):
    variant = make_variant(tmp_path / "variant")
    path = variant / filename
    if content is None:
        path.unlink()
    else:
        path.write_text(content, encoding="utf-8")
    root, run_dir, _container, started = run_startup(
        tmp_path, monkeypatch, ["--model-dir", str(variant)], expect_exit=fragment
    )
    assert started == []
    assert not (run_dir / "world.sdf").exists()
    assert not (root / "runtime" / "manager.json").exists()


class _UnusedNode:
    def __init__(self, *_, **__):
        self.subscriptions = []


def run_bounded_trial(argv, monkeypatch):
    captured = {}

    def fake_run(command, **kwargs):
        captured["command"] = list(command)
        raise SystemExit(0)

    clock = types.ModuleType("gz.msgs10.clock_pb2")
    clock.Clock = type("Clock", (), {})
    transport = types.ModuleType("gz.transport13")
    transport.Node = _UnusedNode
    monkeypatch.setitem(sys.modules, "gz", types.ModuleType("gz"))
    monkeypatch.setitem(sys.modules, "gz.msgs10", types.ModuleType("gz.msgs10"))
    monkeypatch.setitem(sys.modules, "gz.msgs10.clock_pb2", clock)
    monkeypatch.setitem(sys.modules, "gz.transport13", transport)
    monkeypatch.setattr(subprocess, "run", fake_run)
    monkeypatch.setattr(sys, "argv", ["bounded_trial.py"] + argv)
    environment = dict(os.environ)
    path = list(sys.path)
    try:
        with pytest.raises(SystemExit):
            runpy.run_path(str(TRIAL), run_name="__main__")
    finally:
        os.environ.clear()
        os.environ.update(environment)
        sys.path[:] = path
    return captured["command"]


def test_bounded_trial_argv_unchanged_without_model_dir(monkeypatch):
    assert run_bounded_trial([], monkeypatch) == TRIAL_PREFIX


def test_bounded_trial_forwards_model_dir(monkeypatch, tmp_path):
    variant = tmp_path / "variant"
    command = run_bounded_trial(["--model-dir", str(variant)], monkeypatch)
    assert command == TRIAL_PREFIX + ["--model-dir", str(variant)]
