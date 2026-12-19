"""验证无线 Wi-Fi 配网解析、真机定位与视觉面板、以及 1–4 架无人机控制指令下发与可视化。"""

import json
import math
import socket
import struct
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QImage, QMouseEvent
from PySide6.QtWidgets import QApplication

from app.main import LabWindow
from app.nano_wifi import (
    apply_wifi_config,
    format_wifi_summary,
    parse_board_wifi_status,
    validate_wifi_params,
)
from app.onboard_panel import (
    ArmorVisionCanvas,
    OnboardPanel,
    OnboardWorker,
    PREVIEW_PROFILES,
    build_vision_resource_command,
    extract_djpg_frames,
    load_arena_geometry,
    map_inference_point_to_viewport,
    project_tof_points_enu,
)
from app.simulation_panel import GazeboPanel
from scripts import nano_cli
from simulation.localization_metrics import LocalizationMetrics
from simulation.operator_control import build_operator_commands, send_commands_udp


@pytest.fixture(scope="module")
def qapp():
    return QApplication.instance() or QApplication([])


def test_wifi_status_parser_sta_and_ap():
    raw_sta = """===HOST===
licheervnano-8455
===BOOT===
/boot/wifi.sta
===ADDR===
lo               UNKNOWN        127.0.0.1/8
usb1             UP             10.132.85.1/24
wlan0            UP             192.168.1.88/24
===LINK===
Connected to aa:bb:cc:dd:ee:ff (on wlan0)
\tSSID: RM_Lab_5G
\tfreq: 5745
\tsignal: -54 dBm
===AP===
"""
    parsed = parse_board_wifi_status(raw_sta)
    assert parsed["hostname"] == "licheervnano-8455"
    assert parsed["mdns"] == "licheervnano-8455.local"
    assert parsed["mode"] == "sta"
    assert parsed["connected"] is True
    assert parsed["ssid"] == "RM_Lab_5G"
    assert parsed["freq_mhz"] == 5745
    assert parsed["signal_dbm"] == -54
    assert parsed["wlan_ip"] == "192.168.1.88"
    assert parsed["interfaces"]["usb1"] == "10.132.85.1"
    summary = format_wifi_summary(parsed)
    assert "RM_Lab_5G" in summary and "192.168.1.88" in summary

    raw_ap = """===HOST===
licheervnano-8455
===BOOT===
/boot/wifi.ap
===ADDR===
wlan0            UP             192.168.42.1/24
===LINK===
Not connected.
===AP===
ssid=drone-nano-ap
"""
    ap_parsed = parse_board_wifi_status(raw_ap)
    assert ap_parsed["mode"] == "ap"
    assert ap_parsed["ssid"] == "drone-nano-ap"
    assert ap_parsed["wlan_ip"] == "192.168.42.1"


def test_wifi_validation_and_sftp_apply():
    with pytest.raises(ValueError):
        validate_wifi_params("ap", "drone-ap", "short")
    with pytest.raises(ValueError):
        validate_wifi_params("ap", "drone-ap", "12345678", "192.168")

    files = {}

    class FakeFile:
        def __init__(self, path):
            self.path = path
            self.buf = bytearray()

        def __enter__(self):
            return self

        def __exit__(self, *args):
            files[self.path] = bytes(self.buf).decode("utf-8")

        def write(self, data):
            self.buf.extend(data)

    class FakeSftp:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def get_channel(self):
            return self

        def settimeout(self, _t):
            pass

        def remove(self, path):
            files.pop(path, None)

        def open(self, path, _mode):
            return FakeFile(path)

        def chmod(self, _path, _mode):
            pass

    class FakeOut:
        def __init__(self, text):
            self._text = text
            self.channel = type("Ch", (), {"recv_exit_status": lambda _s: 0})()

        def read(self):
            return self._text.encode("utf-8")

    class FakeClient:
        def __init__(self):
            self.commands = []

        def open_sftp(self):
            return FakeSftp()

        def exec_command(self, cmd, **_kw):
            self.commands.append(cmd)
            return None, FakeOut("===HOST===\nnano\n===BOOT===\n/boot/wifi.ap\n===ADDR===\nwlan0 UP 192.168.42.1/24\n===AP===\nssid=rm-ap\n"), FakeOut("")

    client = FakeClient()
    special_psk = "Rm$2026!@#Pass"
    status = apply_wifi_config(client, "ap", "rm-ap", special_psk, ipv4_prefix="192.168.42", wait_s=0.1)
    assert files["/boot/wifi.ssid"] == "rm-ap"
    assert files["/boot/wifi.pass"] == special_psk
    assert files["/boot/wifi.ipv4_prefix"] == "192.168.42"
    assert "/boot/wifi.ap" in files
    # 密码绝不出现在任何远端 shell 命令行中
    assert all(special_psk not in cmd for cmd in client.commands)
    assert status["wlan_ip"] == "192.168.42.1"


@pytest.mark.parametrize("fleet_count", [1, 2, 3, 4])
def test_operator_commands_and_udp_delivery_for_1_to_4_drones(tmp_path, fleet_count):
    spawns = [{"id": i, "x": float(i) * 0.8, "y": -0.5, "z": 0.55} for i in range(fleet_count)]
    vehicles = list(range(fleet_count))

    # 1. 多机指点飞行：2–4 架时自动保留安全编队偏移，单机时精确命中目标
    goto_cmds = build_operator_commands(
        "goto",
        vehicles,
        sequence=100,
        spawns=spawns,
        formation=True,
        x_m=3.0,
        y_m=2.0,
        z_m=1.4,
        yaw_rad=0.5,
        max_speed_mps=0.9,
    )
    assert len(goto_cmds) == fleet_count
    if fleet_count == 1:
        assert (goto_cmds[0]["x_m"], goto_cmds[0]["y_m"]) == (3.0, 2.0)
    else:
        pts = [(c["x_m"], c["y_m"]) for c in goto_cmds]
        for idx, a in enumerate(pts):
            for b in pts[idx + 1 :]:
                assert math.dist(a, b) >= 0.25

    # 2. 速度与其余全套动作校验并测试真实回环 UDP 投递
    sockets = []
    try:
        base_port = 34200 + fleet_count * 10
        for i in range(fleet_count):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(("127.0.0.1", base_port + i))
            s.settimeout(1.0)
            sockets.append(s)

        vel_cmds = build_operator_commands(
            "velocity",
            vehicles,
            sequence=500,
            vx_flu_mps=0.4,
            vy_flu_mps=-0.2,
            vz_flu_mps=0.1,
            yaw_rate_rad_s=0.3,
            duration_s=1.5,
        )
        sent = send_commands_udp(vel_cmds, port_base=base_port, run_dir=tmp_path)
        assert sent == fleet_count
        for i, s in enumerate(sockets):
            received = json.loads(s.recv(4096).decode("utf-8"))
            assert received["vehicle"] == i
            assert received["action"] == "velocity"
            assert received["vx_flu_mps"] == 0.4
        audit_lines = (tmp_path / "operator_commands.jsonl").read_text(encoding="utf-8").splitlines()
        assert len(audit_lines) == fleet_count
    finally:
        for s in sockets:
            s.close()


@pytest.mark.parametrize("fleet_count", [1, 2, 3, 4])
def test_simulation_panel_control_visualization_1_to_4_drones(qapp, tmp_path, fleet_count):
    run_dir = tmp_path / f"run_{fleet_count}"
    run_dir.mkdir()
    runtime = tmp_path / "simulation" / "runtime"
    runtime.mkdir(parents=True, exist_ok=True)

    map_cfg = {
        "name": "test_arena",
        "label": "测试场地",
        "spawns": [{"id": i, "x": i * 0.7, "y": 0.0, "z": 0.5, "yaw": 0.0} for i in range(fleet_count)],
        "walls": [{"x1": -4, "y1": -4, "x2": 4, "y2": -4, "z_min": 0, "z_max": 2}],
    }
    (runtime / "manager.json").write_text(
        json.dumps({"run_dir": str(run_dir), "map": map_cfg}),
        encoding="utf-8",
    )

    truth_rows = [
        {"kind": "truth_evaluation_only", "vehicle": i, "sim_time_us": 1_000_000, "x_m": i * 0.7, "y_m": 0.0, "z_m": 1.2}
        for i in range(fleet_count)
    ]
    (run_dir / "truth_evaluation_only.jsonl").write_text(
        "\n".join(json.dumps(r) for r in truth_rows) + "\n",
        encoding="utf-8",
    )

    for i in range(fleet_count):
        comp_rows = [
            {
                "schema": 1,
                "kind": "estimate",
                "source": "ESTIMATE",
                "vehicle": i,
                "sim_time_us": 1_000_000,
                "x_m": i * 0.7,
                "y_m": 0.1,
                "z_m": 1.2,
                "yaw_rad": 0.0,
                "xy_valid": True,
                "xy_structural_valid": True,
                "flow_valid": True,
                "z_valid": True,
            },
            {
                "kind": "operator_command",
                "source": "ESTIMATE",
                "vehicle": i,
                "sim_time_us": 1_000_000,
                "sequence": 10 + i,
                "action": "goto",
                "target_enu_m": [2.0 + i * 0.5, 1.5, 1.2],
            },
            {
                "kind": "command_request",
                "source": "ESTIMATE",
                "vehicle": i,
                "sim_time_us": 1_000_000,
                "command": "OFFBOARD",
            },
            {
                "schema": 1,
                "kind": "control_intention",
                "source": "ESTIMATE",
                "vehicle": i,
                "sim_time_us": 1_020_000,
                "command_source": "operator",
                "mode": "MANUAL_GOTO",
                "vx_flu_mps": 0.55,
                "vy_flu_mps": 0.10,
                "vz_flu_mps": 0.0,
                "yaw_rate_ref_rad_s": 0.2,
                "yaw_rad": 0.0,
                "target_enu_m": [2.0 + i * 0.5, 1.5, 1.2],
                "armed": True,
                "offboard_active": True,
                "landed": False,
                "safe_to_arm": True,
            },
        ]
        (run_dir / f"companion_{i}.jsonl").write_text(
            "\n".join(json.dumps(r) for r in comp_rows) + "\n",
            encoding="utf-8",
        )

    metrics = LocalizationMetrics(run_dir, vehicle_count=fleet_count).poll()
    assert len(metrics["vehicles"]) == fleet_count
    assert metrics["vehicles"][0]["control"]["mode"] == "MANUAL_GOTO"
    assert metrics["vehicles"][0]["control"]["last_operator_action"] == "goto"

    panel = GazeboPanel(tmp_path)
    panel.timer.stop()
    panel.resize(1360, 960)
    panel.refresh()
    deadline = __import__("time").monotonic() + 3.0
    while panel.refresh_worker is not None and __import__("time").monotonic() < deadline:
        qapp.processEvents()

    assert panel.control_target.count() == fleet_count + 1
    assert panel.control_table.rowCount() == fleet_count
    assert panel.control_table.item(0, 1).text() == "人工接管"
    assert panel.control_table.item(0, 2).text() == "人工指点"
    assert "Offboard" in panel.control_table.item(0, 3).text()

    # 测试地图点击拾取目标 X/Y 坐标
    panel.map_view.resize(640, 360)
    center_click = QMouseEvent(
        QMouseEvent.Type.MouseButtonPress,
        QPointF(320.0, 180.0),
        QPointF(320.0, 180.0),
        Qt.MouseButton.LeftButton,
        Qt.MouseButton.LeftButton,
        Qt.KeyboardModifier.NoModifier,
    )
    panel.map_view.mousePressEvent(center_click)
    assert panel.map_view.selected_point is not None
    assert not panel.grab().isNull()
    panel.close()


@pytest.mark.parametrize("side", [1, 3, 8])
def test_project_tof_square_grid(side):
    mount = {
        "translation_m": [0.2, 0.1, 0.0],
        "yaw_rad": 0.0,
        "pitch_down_rad": 0.0,
        "hfov_rad": math.pi / 2,
        "vfov_rad": math.pi / 2,
        "min_range_m": 0.05,
        "max_range_m": 4.0,
    }
    origin, hits = project_tof_points_enu(
        [1.0, 2.0, 0.3], 0.0, mount, [1200] * side**2, [1] * side**2
    )
    assert origin == pytest.approx((1.2, 2.1))
    assert len(hits) == side**2
    assert hits[0] == pytest.approx((2.4, 2.1 + 1.2 * (side - 1) / side))
    assert hits[-1] == pytest.approx((2.4, 2.1 - 1.2 * (side - 1) / side))
    assert project_tof_points_enu([0, 0, 0], 0.0, mount, [1200] * 2, [1] * 2) == []
    assert project_tof_points_enu([0, 0, 0], 0.0, mount, [1200] * 4, [1] * 3) == []


def test_load_arena_geometry_preserves_four_sensor_mounts(tmp_path):
    path = tmp_path / "arena.json"
    sensors = [{"mount": {"translation_m": [index, 0, 0]}} for index in range(4)]
    path.write_text(json.dumps({"sensors": sensors}), encoding="utf-8")
    mounts = load_arena_geometry(path)["mounts"]
    assert [mount["translation_m"] for mount in mounts] == [
        [index, 0.0, 0.0] for index in range(4)
    ]


def test_onboard_panel_and_lab_window_tab_integration(qapp):
    root = Path(__file__).resolve().parents[1]
    geo = load_arena_geometry(root / "onboard" / "config" / "onboard_vision_example.json")
    assert len(geo["walls"]) >= 1
    window = LabWindow()
    window.resize(1360, 940)
    assert window.tabs.count() == 4
    assert [window.tabs.tabText(i) for i in range(4)] == [
        "真机调试",
        "多机仿真",
        "设备与配网",
        "软件工具",
    ]
    assert window.tabs.widget(0) is window.onboard_panel
    assert window.tabs.widget(1) is window.gazebo_panel
    assert not hasattr(window, "research_panel")
    assert not hasattr(window, "help")
    assert not hasattr(window, "tools_tabs")
    window.tabs.setCurrentWidget(window.onboard_panel)

    panel: OnboardPanel = window.onboard_panel
    panel.consume_record(
        {
            "type": "localization",
            "time_us": 500_000,
            "position_m": [1.15, 1.85, 0.35],
            "velocity_mps": [0.1, -0.05, 0.0],
            "yaw_rad": 0.4,
            "xy_uncertainty_m": 0.06,
            "xy_valid": True,
            "z_valid": True,
            "armed": False,
            "offboard": False,
            "time_sync": True,
            "imu_bias_ready": True,
            "vision_completed": 12,
        }
    )
    panel.consume_record(
        {
            "type": "tof_frame",
            "sensor": 3,
            "time_us": 500_000,
            "time_sync": True,
            "distance_mm": [1100] * 9,
            "valid": [1] * 8 + [0],
        }
    )
    assert panel.loc_tiles["tof"].value.text() == "#3:8/9"
    img = QImage(640, 480, QImage.Format.Format_RGB888)
    img.fill(Qt.GlobalColor.darkGray)
    panel.vision_canvas.set_image(img)
    panel.consume_record(
        {
            "type": "vision",
            "sequence": 3,
            "image_size": [640, 480],
            "detections": 1,
            "candidates": [
                {
                    "class_id": 3,
                    "color_id": 0,
                    "size": 0,
                    "score": 0.94,
                    "corners_px": [[260, 250], [260, 210], [360, 210], [360, 250]],
                }
            ],
            "pnp_valid": True,
            "class_id": 3,
            "color_id": 0,
            "score": 0.94,
            "reprojection_error_px": 1.15,
            "corners_px": [[260, 250], [260, 210], [360, 210], [360, 250]],
            "camera_rdf_m": [0.02, -0.01, 1.38],
            "body_flu_m": [1.42, -0.02, 0.01],
            "compute_ms": 37.4,
            "pnp_ms": 1.4,
        }
    )
    assert len(geo["apriltags"]) >= 1
    panel.consume_record(
        {
            "type": "apriltag",
            "sequence": 4,
            "time_us": 520_000,
            "time_sync": True,
            "image_size": [640, 480],
            "detections": 1,
            "candidates": [
                {
                    "tag_id": 0,
                    "hamming": 0,
                    "decision_margin": 68.5,
                    "corners_px": [[420, 290], [500, 290], [500, 210], [420, 210]],
                }
            ],
            "tag_id": 0,
            "accepted": True,
            "calibration_mode": "pre_takeoff_init",
            "decision_margin": 68.5,
            "reprojection_error_px": 0.42,
            "imu_rp_err_deg": 0.9,
            "imu_rp_checked": True,
            "yaw_obs_deg": 14.9,
            "corners_px": [[420, 290], [500, 290], [500, 210], [420, 210]],
            "camera_rdf_m": [0.18, -0.02, 1.18],
            "body_flu_m": [1.23, -0.18, 0.02],
            "compute_ms": 4.7,
        }
    )
    window.apply_theme(True)
    assert not panel.grab().isNull()
    window.apply_theme(False)
    assert "3号步兵" in panel.vis_tiles["target"].value.text()
    assert "ID #0" in panel.vis_tiles["apriltag"].value.text()
    assert "起飞前对齐" in panel.vis_tiles["apriltag"].value.text()
    assert "+14.9°" in panel.vis_tiles["apriltag_pose"].value.text()
    assert "ToF #0" in nano_cli.format_onboard_summary(
        {"type": "tof_frame", "sensor": 0, "distance_mm": [900] * 64, "valid": [1] * 64, "time_sync": True}
    )
    tag_summary = nano_cli.format_onboard_summary(
        {
            "type": "apriltag",
            "sequence": 4,
            "tag_id": 0,
            "accepted": True,
            "calibration_mode": "pre_takeoff_init",
            "yaw_obs_deg": 14.9,
            "imu_rp_err_deg": 0.9,
            "camera_rdf_m": [0.18, -0.02, 1.18],
            "compute_ms": 4.7,
        }
    )
    assert "AprilTag" in tag_summary and "ID=0" in tag_summary
    window.close()


def test_vision_resource_hot_control_and_feedback(qapp, tmp_path):
    # 1. 验证命令构造与越界裁剪
    with pytest.raises(ValueError):
        build_vision_resource_command(preset="invalid_mode")

    c_preset = build_vision_resource_command(preset="apriltag_only", source="unit")
    assert c_preset == {
        "cmd": "set_vision_resource",
        "preset": "apriltag_only",
        "auto_flight_policy": False,
        "source": "unit",
    }

    c_custom = build_vision_resource_command(
        preset="custom",
        armor_share_pct=135.0,
        armor_enabled=True,
        armor_max_hz=250.0,
        armor_nice=-50,
        apriltag_enabled=True,
        apriltag_max_hz=90.0,
        apriltag_nice=40,
        auto_flight_policy=True,
    )
    assert c_custom["armor_share_pct"] == 100.0
    assert c_custom["armor_max_hz"] == 120.0
    assert c_custom["armor_nice"] == -20
    assert c_custom["apriltag_max_hz"] == 60.0
    assert c_custom["apriltag_nice"] == 19
    assert c_custom["auto_flight_policy"] is True

    # 2. 验证 OnboardPanel 快捷预设、滑条、自定义热下发队列及板端 vision_resource 状态回显同步
    root = Path(__file__).resolve().parents[1]
    panel = OnboardPanel(root)
    panel.resize(1280, 860)

    dummy_cfg = tmp_path / "dummy.json"
    dummy_cfg.write_text("{}", encoding="utf-8")
    fake_worker = OnboardWorker(root, {"host": "10.132.85.1", "port": 22, "user": "root"}, "", "vision_live", dummy_cfg)
    panel.worker = fake_worker

    panel.apply_resource_preset("apriltag_only")
    raw_1 = json.loads(fake_worker.cmd_queue.get_nowait().decode("utf-8"))
    assert raw_1["preset"] == "apriltag_only" and raw_1["auto_flight_policy"] is False
    assert panel.ratio_slider.value() == 0
    assert panel.armor_en_chk.isChecked() is False

    panel.ratio_slider.setValue(65)
    panel.apply_resource_ratio_from_slider()
    raw_2 = json.loads(fake_worker.cmd_queue.get_nowait().decode("utf-8"))
    assert raw_2["armor_share_pct"] == 65.0

    panel.armor_en_chk.setChecked(True)
    panel.armor_hz_spin.setValue(12.0)
    panel.armor_nice_spin.setValue(1)
    panel.tag_en_chk.setChecked(True)
    panel.tag_hz_spin.setValue(5.0)
    panel.tag_nice_spin.setValue(4)
    panel.apply_custom_resource()
    raw_3 = json.loads(fake_worker.cmd_queue.get_nowait().decode("utf-8"))
    assert raw_3["preset"] == "custom" and raw_3["armor_max_hz"] == 12.0 and raw_3["apriltag_max_hz"] == 5.0

    # 板端回传确认帧时自动同步控件与 HUD，且不触发循环重发
    panel.consume_record(
        {
            "type": "vision_resource",
            "revision": 7,
            "source": "host_gui_preset",
            "preset": "balanced",
            "armor_share_pct": 50.0,
            "armor_available": True,
            "armor_enabled": True,
            "armor_max_hz": 10.0,
            "armor_nice": 2,
            "apriltag_available": True,
            "apriltag_enabled": True,
            "apriltag_max_hz": 6.0,
            "apriltag_nice": 2,
            "auto_flight_policy": False,
        }
    )
    assert fake_worker.cmd_queue.empty()
    assert panel.ratio_slider.value() == 50
    assert "均衡双开" in panel.res_status_label.text() and "rev#7" in panel.res_status_label.text()
    assert not panel.grab().isNull()

    res_summary = nano_cli.format_onboard_summary(
        {
            "type": "vision_resource",
            "revision": 7,
            "preset": "balanced",
            "armor_share_pct": 50.0,
            "armor_enabled": True,
            "armor_max_hz": 10.0,
            "armor_nice": 2,
            "apriltag_enabled": True,
            "apriltag_max_hz": 6.0,
            "apriltag_nice": 2,
            "source": "host_gui",
        }
    )
    assert "算力分配" in res_summary and "balanced" in res_summary

    panel.worker = None
    panel.close()


def test_preview_coordinate_mapping_across_resolutions(qapp):
    canvas = ArmorVisionCanvas()
    canvas.resize(680, 500)
    armor_corners = [[160, 360], [160, 120], [480, 120], [480, 360]]
    tag_corners = [[290, 270], [350, 270], [350, 210], [290, 210]]
    canvas.set_vision({"type": "vision", "image_size": [640, 480], "corners_px": armor_corners})
    canvas.set_apriltag({"type": "apriltag", "image_size": [640, 480], "corners_px": tag_corners})

    try:
        for preview_size in ((320, 240), (480, 360), (640, 480), None):
            image = None
            if preview_size is not None:
                image = QImage(*preview_size, QImage.Format.Format_RGB888)
                image.fill(Qt.GlobalColor.darkGray)
            canvas.set_image(image)
            with patch(
                "app.onboard_panel.map_inference_point_to_viewport",
                wraps=map_inference_point_to_viewport,
            ) as mapper:
                assert not canvas.grab().isNull()

            overlay_calls = [call.args for call in mapper.call_args_list]
            assert [list(args[:2]) for args in overlay_calls] == armor_corners + tag_corners
            for args in overlay_calls:
                px, py = args[:2]
                mapped = map_inference_point_to_viewport(*args)
                assert (mapped.x(), mapped.y()) == pytest.approx((px + 20, py + 10), rel=0, abs=1e-7)
            center = map_inference_point_to_viewport(320, 240, *overlay_calls[0][2:])
            assert (center.x(), center.y()) == pytest.approx((340, 250), rel=0, abs=1e-7)
    finally:
        canvas.close()


def test_extract_djpg_frames_streaming_and_resync():
    first_payload = b"\xff\xd8first-jpeg\xff\xd9"
    second_payload = b"\xff\xd8" + b"second-jpeg-data" * 3 + b"\xff\xd9"
    first_packet = struct.pack("<4sIQI", b"DJPG", len(first_payload), 10, 250) + first_payload
    second_packet = struct.pack("<4sIQI", b"DJPG", len(second_payload), 11, 100) + second_payload
    split = len(second_packet) // 2
    buf = bytearray(b"garbageXYZ" + first_packet + second_packet[:split])

    assert extract_djpg_frames(buf) == [(first_payload, 10, 25.0)]
    assert buf == second_packet[:split]

    buf.extend(second_packet[split:])
    assert extract_djpg_frames(buf) == [(second_payload, 11, 10.0)]
    assert not buf


def test_onboard_panel_default_pure_telemetry_and_preview_toggle(qapp):
    root = Path(__file__).resolve().parents[1]
    panel = OnboardPanel(root)
    checkbox = panel.preview_enable_chk
    profile_combo = panel.preview_profile_combo
    canvas = panel.vision_canvas

    try:
        assert checkbox.isChecked() is False
        assert profile_combo.currentData() == "off"
        assert canvas.image is None

        checkbox.setChecked(True)
        assert profile_combo.currentData() == "eco"
        eco = PREVIEW_PROFILES[profile_combo.currentData()]
        assert (eco["width"], eco["height"], eco["fps"]) == (320, 240, 10)

        for profile, enabled in (("balanced", True), ("hd", True), ("off", False), ("balanced", True)):
            profile_combo.setCurrentIndex(profile_combo.findData(profile))
            assert profile_combo.currentData() == profile
            assert checkbox.isChecked() is enabled

        worker = SimpleNamespace(action="vision_live", ssh_fallback=False, set_preview_enabled=Mock())
        panel.worker = worker
        vision_record = {
            "type": "vision",
            "image_size": [640, 480],
            "detections": 1,
            "corners_px": [[160, 360], [160, 120], [480, 120], [480, 360]],
        }
        apriltag_record = {
            "type": "apriltag",
            "image_size": [640, 480],
            "tag_id": 0,
            "detections": 1,
            "corners_px": [[290, 270], [350, 270], [350, 210], [290, 210]],
        }
        panel.consume_record(vision_record)
        panel.consume_record(apriltag_record)

        image = QImage(480, 360, QImage.Format.Format_RGB888)
        image.fill(Qt.GlobalColor.darkGray)
        panel._on_preview_stats(image, 15.0, 12.0, "TCP直连")
        assert canvas.image is not None

        checkbox.setChecked(False)
        worker.set_preview_enabled.assert_called_once_with(False)
        assert canvas.image is None
        assert canvas.transport_mode == "纯遥测"
        assert canvas.vision_record is vision_record
        assert canvas.apriltag_record is apriltag_record
        assert not canvas.grab().isNull()
    finally:
        panel.worker = None
        panel.close()
