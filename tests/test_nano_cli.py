"""验证 scripts/nano_cli.py 的配置读写、摘要格式化与 VS Code JSON 配置文件合法性。"""

import json
from pathlib import Path

from scripts import nano_cli


def test_save_local_config_strips_password(tmp_path, monkeypatch):
    cfg_file = tmp_path / "local.json"
    monkeypatch.setattr(nano_cli, "LOCAL_CONFIG_PATH", cfg_file)
    nano_cli.save_local_config(
        {
            "ssh": {"host": " 192.168.42.1 ", "port": 22, "user": ""},
            "vehicle": 0,
            "password": "should-never-be-saved",
        }
    )
    saved = json.loads(cfg_file.read_text(encoding="utf-8"))
    assert "password" not in saved
    assert saved["ssh"] == {"host": "192.168.42.1", "port": 22, "user": "root"}


def test_vscode_configs_are_valid_json():
    vscode_dir = Path(__file__).resolve().parents[1] / ".vscode"
    for name in ("tasks.json", "launch.json", "c_cpp_properties.json", "settings.json"):
        data = json.loads((vscode_dir / name).read_text(encoding="utf-8"))
        assert isinstance(data, dict)

    tasks = json.loads((vscode_dir / "tasks.json").read_text(encoding="utf-8"))["tasks"]
    labels = {item["label"] for item in tasks}
    assert len(tasks) == 8
    assert "编译真机机载主控程序 (onboard)" in labels
    assert "一键编译并下载真机主控程序到 Nano" in labels
    assert "无线 Nano: 局域网扫描并自动填入 Nano IP" in labels
    assert "无线 Nano: 一键免密配对与安装发现信标" in labels
    assert "调试 Nano: 检查板端连接与外设" in labels
    assert "编译 Nano 发现信标 (drone-beacon)" in labels
    assert "启动 Drone Lab 图形实验台" in labels
    assert "运行测试" in labels
    default_builds = [
        item["label"]
        for item in tasks
        if isinstance(item.get("group"), dict)
        and item["group"].get("kind") == "build"
        and item["group"].get("isDefault") is True
    ]
    assert default_builds == ["编译真机机载主控程序 (onboard)"]


def test_program_selection_targets_onboard():
    parser = nano_cli.build_parser()
    assert parser.parse_args(["run"]).program == "onboard"
    assert parser.parse_args(["run", "--program", "onboard"]).program == "onboard"
    assert parser.parse_args(["pair", "--vehicle", "2"]).vehicle == 2
    disc_args = parser.parse_args(["discover", "--use", "--timeout", "0.8"])
    assert disc_args.use is True and disc_args.timeout == 0.8 and disc_args.usb is False
    usb_args = parser.parse_args(["discover", "--usb"])
    assert usb_args.usb is True
    binary, remote = nano_cli.program_paths("onboard")
    assert binary.name == "drone-onboard" and remote == "/tmp/drone-lab/drone-onboard"


def test_onboard_bundle_rewrites_nested_relative_maps(tmp_path):
    maps = tmp_path / "maps"
    maps.mkdir()
    mesh = maps / "room.rmtmap"
    mesh.write_bytes(b"test mesh")
    geometry = {"terrain_triangles_file": "room.rmtmap", "walls": []}
    map_file = maps / "room.json"
    map_file.write_text(json.dumps(geometry), encoding="utf-8")
    config = tmp_path / "onboard.json"
    config.write_text(json.dumps({"map": "maps/room.json"}), encoding="utf-8")

    bundle = nano_cli.onboard_bundle(config)
    assert bundle["terrain.bin"] == mesh.resolve()
    assert json.loads(bundle["map.json"]) == {"terrain_triangles_file": "terrain.bin", "walls": []}
    assert json.loads(bundle["onboard.json"]) == {"map": "map.json"}
    assert json.loads(map_file.read_text(encoding="utf-8")) == geometry


def test_format_onboard_summary():
    text = nano_cli.format_onboard_summary(
        {"position_m": [1, -2, 3], "xy_valid": True, "z_valid": False,
         "time_sync": True, "imu_bias_ready": False}
    )
    assert "ENU=(+1.000, -2.000, +3.000) m" in text
    assert "XY=1 | Z=0 | 时钟同步=1 | IMU 零偏=0" in text

    tof_line = nano_cli.format_onboard_summary(
        {
            "type": "tof_frame",
            "sensor": 3,
            "time_sync": True,
            "distance_mm": [900, 1100, 0, 1250],
            "valid": [1, 1, 0, 1],
        }
    )
    assert "ToF #3" in tof_line
    assert "3/4" in tof_line
    assert "900..1250 mm" in tof_line


def test_format_onboard_vision_summary():
    line = nano_cli.format_onboard_summary(
        {
            "type": "vision",
            "sequence": 9,
            "detections": 2,
            "pnp_valid": True,
            "class_id": 3,
            "color_id": 0,
            "score": 0.92,
            "body_flu_m": [0.91, -0.03, 0.01],
            "compute_ms": 18.5,
            "pnp_ms": 0.4,
        }
    )
    assert "NPU 视觉" in line
    assert "类别=3" in line
    assert "+0.910, -0.030, +0.010" in line
