"""验证 scripts/nano_cli.py 的配置读写、摘要格式化与 VS Code JSON 配置文件合法性。"""

import json
from pathlib import Path

from scripts import nano_cli


def test_format_record_summary_tof_and_attitude():
    tof = {
        "schema": 1,
        "type": "tof",
        "source": "NANO",
        "vehicle": 0,
        "sensor": 0,
        "sequence": 12,
        "temperature_c": 41,
        "data_read_us": 2750,
        "distance_mm": [800 + idx for idx in range(64)],
        "status": [5] * 60 + [0] * 4,
    }
    tof_line = nano_cli.format_record_summary(tof)
    assert "ToF #0" in tof_line
    assert "60/64" in tof_line
    assert "827 mm" in tof_line
    assert "41°C" in tof_line

    attitude = {
        "schema": 1,
        "type": "attitude",
        "source": "NANO",
        "mavlink_sequence": 7,
        "roll_deg": 1.25,
        "pitch_deg": -2.5,
        "yaw_deg": 90.0,
    }
    att_line = nano_cli.format_record_summary(attitude)
    assert "Roll=  +1.25°" in att_line
    assert "Pitch=  -2.50°" in att_line
    assert "Yaw= +90.00°" in att_line


def test_save_local_config_strips_password(tmp_path, monkeypatch):
    cfg_file = tmp_path / "local.json"
    monkeypatch.setattr(nano_cli, "LOCAL_CONFIG_PATH", cfg_file)
    nano_cli.save_local_config(
        {
            "ssh": {"host": " 192.168.42.1 ", "port": 22, "user": ""},
            "sensors": [{"bus": "/dev/i2c-1", "address": "0x29"}],
            "hz": 10,
            "vehicle": 0,
            "tty": "",
            "baud": 115200,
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
    assert "编译 Nano 采集程序" in labels
    assert "一键编译并下载到 Nano" in labels
    assert "一键编译 + 下载 + 实机监控调试" in labels
    assert "运行测试" in labels