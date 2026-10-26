"""Exercise flight-feedback expiry through the runner's loopback MAVLink input."""

import json
import math
import os
import signal
import socket
import struct
import subprocess
import tempfile
import time
import unittest
from pathlib import Path


BINARY = Path(os.environ.get(
    "DRONE_COMPANION_BIN", "/home/devcontainers/drone-sim/build-companion/drone_companion_runner"))


def recorded_rows(path):
    data = path.read_text(encoding="utf-8")
    complete = data[:data.rfind("\n") + 1]
    return [json.loads(line) for line in complete.splitlines()]


def mavlink_packet(message_id, payload, crc_extra, system=1, component=1):
    header = bytes((len(payload), 0, system, component, message_id))
    checksum = 0xFFFF
    for byte in header + payload + bytes((crc_extra,)):
        value = byte ^ (checksum & 0xFF)
        value ^= (value << 4) & 0xFF
        checksum = ((checksum >> 8) ^ (value << 8) ^ (value << 3) ^ (value >> 4)) & 0xFFFF
    return b"\xfe" + header + payload + struct.pack("<H", checksum)


@unittest.skipUnless(BINARY.is_file(), "drone_companion_runner binary required")
class FlightFeedbackIOTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.status = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.status.close)
        self.status.bind(("127.0.0.1", 18100))
        self.status.settimeout(0.1)
        self.mav = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(self.mav.close)
        self.mav.bind(("127.0.0.1", 0))
        self.mav.settimeout(0.02)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
            reservation.bind(("127.0.0.1", 0))
            self.runner_port = reservation.getsockname()[1]
        map_document = {"spawns": [{"id": 240, "x": 0, "y": 0, "z": 0.516}], "walls": []}
        if self._testMethodName == "test_imu_acceleration_yaw_dependent_contract":
            # 压力确认与本机测量扰动屏蔽只在视觉接触配置下启用。
            map_document["team_mission"] = {"visual_contact": True}
        (self.root / "map.json").write_text(json.dumps(map_document), encoding="utf-8")
        (self.root / "config.json").write_text(json.dumps({
            "mission": {"mode": "team_contact"}}), encoding="utf-8")
        self.errors = (self.root / "stderr.log").open("w", encoding="utf-8")
        self.addCleanup(self.errors.close)
        tof_height_opt_in = self._testMethodName == "test_tof_height_input_recording_opt_in"
        self.process = subprocess.Popen([
            str(BINARY), "--offboard", "--arm", "--vehicle", "240", "--map", str(self.root / "map.json"),
            "--config", str(self.root / "config.json"), "--runtime", str(self.root),
            "--mavlink-local-port", str(self.runner_port),
            "--mavlink-remote-port", str(self.mav.getsockname()[1]),
            "--imu-clock", "gazebo" if self._testMethodName ==
            "test_gazebo_imu_clock_preserves_source_epoch" else "arrival",
        ], stdout=subprocess.DEVNULL, stderr=self.errors,
            env={**os.environ, "DRONE_RECORD_IMU_INPUT":
                 "1" if tof_height_opt_in or self._testMethodName in (
                     "test_attitude_and_acceleration_share_imu_epoch",
                     "test_gazebo_imu_clock_preserves_source_epoch",
                     "test_imu_acceleration_yaw_dependent_contract") else "0",
                 "DRONE_RECORD_FLOW_INPUT":
                 "1" if tof_height_opt_in or
                 self._testMethodName == "test_flow_input_recording_opt_in" else "0",
                 "DRONE_RECORD_LANDING_INPUT":
                 "1" if tof_height_opt_in else "0",
                 "DRONE_RECORD_TOF_INPUT":
                 "1" if tof_height_opt_in else "0",
                 "DRONE_RECORD_HEIGHT_INPUT":
                 "1" if tof_height_opt_in else "0"})
        self.addCleanup(self.stop_runner)
        self.receive_status()

    def stop_runner(self):
        self.process.terminate()
        self.process.wait(timeout=5)

    def receive_status(self, predicate=lambda row: True, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.assertIsNone(self.process.poll(), (self.root / "stderr.log").read_text(encoding="utf-8"))
            try:
                row = json.loads(self.status.recv(16384))
            except socket.timeout:
                continue
            if row.get("vehicle") == 240 and predicate(row):
                return row
        self.fail("Expected runner status did not arrive")

    def send_heartbeat(self, armed=False, system=1, component=1, system_status=4, main_mode=6):
        payload = struct.pack("<IBBBBB", main_mode << 16, 2, 12, 128 if armed else 0, system_status, 3)
        self.mav.sendto(mavlink_packet(0, payload, 50, system, component), ("127.0.0.1", self.runner_port))

    def send_landed(self, on_ground=True, system=1, component=1):
        payload = bytes((0, 1 if on_ground else 2))
        self.mav.sendto(mavlink_packet(245, payload, 130, system, component), ("127.0.0.1", self.runner_port))

    def grounded(self):
        self.send_heartbeat()
        self.send_landed()
        return self.receive_status(lambda row: row["landed"] and not row["armed"])

    def send_imu_attitude(self, stamp):
        attitude = struct.pack("<Iffffff", stamp // 1000, 0, 0, 0, 0, 0, 0)
        self.mav.sendto(mavlink_packet(30, attitude, 39), ("127.0.0.1", self.runner_port))
        imu = struct.pack("<Q13fH", stamp, 0, 0, -9.80665, 0, 0, 0, 0, 0, 0, 1013.25, 0, 0, 20, 0xFFFF)
        self.mav.sendto(mavlink_packet(105, imu, 93), ("127.0.0.1", self.runner_port))

    def send_flow(self, stamp, vx=0.0, vy=0.0, quality=1.0, variance=0.001):
        self.mav.sendto(json.dumps({
            "schema": 1, "kind": "optical_flow", "vehicle": 240, "sim_time_us": stamp,
            "vx_body_mps": vx, "vy_body_mps": vy, "quality": quality,
            "variance_m2s2": variance}).encode("utf-8"), ("127.0.0.1", 16240))

    def send_tof(self, stamp, sensor=0, distance=1.0):
        self.mav.sendto(json.dumps({
            "schema": 1, "kind": "tof", "vehicle": 240, "sim_time_us": stamp,
            "sensor": sensor, "distance_m": [distance] * 64,
            "valid": [True] * 64}).encode("utf-8"), ("127.0.0.1", 16240))

    def send_height(self, stamp, z_world=0.516):
        self.mav.sendto(json.dumps({"schema": 1, "kind": "height_assist", "source": "SIM_HEIGHT_ASSIST",
            "vehicle": 240, "sim_time_us": stamp, "z_world_m": z_world}).encode("utf-8"),
            ("127.0.0.1", 16240))

    def send_sensors(self, stamp, observation_stamp=None):
        self.send_imu_attitude(stamp)
        self.mav.sendto(json.dumps({"schema": 1, "kind": "height_assist", "source": "SIM_HEIGHT_ASSIST",
            "vehicle": 240, "sim_time_us": observation_stamp or stamp, "z_world_m": 0.516}).encode("utf-8"),
            ("127.0.0.1", 16240))
        self.send_flow(observation_stamp or stamp)

    def test_landing_alignment_near_platform_does_not_latch_airborne_stranding(self):
        started = time.monotonic()
        sequence = 0

        def pump(aligning):
            nonlocal sequence
            self.send_heartbeat(armed=aligning)
            self.send_landed(on_ground=not aligning)
            stamp = 1_000_000 + int((time.monotonic() - started) * 1e6)
            self.send_sensors(stamp)
            sequence += 1
            command = {"kind": "team_command", "vehicle": 240, "sequence": sequence,
                       "sim_time_us": stamp, "phase": "RETURN_ALL" if aligning else "TAKEOFF",
                       "mission_phase": "LAND_ALL" if aligning else "TAKEOFF", "active_vehicle": -1,
                       "target_x_m": 0, "target_y_m": 0, "target_z_m": .58,
                       "target_yaw_rad": 0, "contact_speed_mps": 0}
            self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
            time.sleep(.02)

        while time.monotonic() - started < 9.3:
            pump(False)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            pump(True)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        self.assertFalse(any(row.get("kind") == "unrecoverable" for row in rows))
        self.assertTrue(any(row.get("kind") == "control_intention" and row.get("mode") == "RETURN_ALL"
                            and row.get("safe_to_arm") for row in rows))

    def test_ground_feedback_expires_while_heartbeats_continue(self):
        self.grounded()
        deadline = time.monotonic() + 0.8
        while time.monotonic() < deadline:
            self.send_heartbeat()
            time.sleep(0.05)
        row = self.receive_status(lambda row: not row["landed"], timeout=0.5)
        self.assertFalse(row["armed"])
        self.assertTrue(row["heartbeat_fresh"])
        self.assertFalse(row["landed_fresh"])
        self.send_landed()
        self.receive_status(lambda row: row["landed"])

    def test_vertical_takeoff_suppresses_lateral_and_yaw_position_corrections(self):
        self.stop_runner()
        path = self.root / "map.json"
        config = json.loads(path.read_text(encoding="utf-8"))
        config["team_mission"] = {"vertical_takeoff": True}
        path.write_text(json.dumps(config), encoding="utf-8")
        self.process = subprocess.Popen([
            str(BINARY), "--offboard", "--arm", "--vehicle", "240", "--map", str(path),
            "--config", str(self.root / "config.json"), "--runtime", str(self.root),
            "--mavlink-local-port", str(self.runner_port),
            "--mavlink-remote-port", str(self.mav.getsockname()[1])],
            stdout=subprocess.DEVNULL, stderr=self.errors)
        started = time.monotonic()
        sequence = 0
        while time.monotonic() - started < 9.5:
            self.send_heartbeat(armed=False)
            self.send_landed()
            stamp = 1_000_000 + int((time.monotonic() - started) * 1e6)
            self.send_sensors(stamp)
            sequence += 1
            command = {"kind": "team_command", "vehicle": 240, "sequence": sequence,
                       "sim_time_us": stamp, "phase": "TAKEOFF", "active_vehicle": -1,
                       "target_x_m": 1.0, "target_y_m": 1.0, "target_z_m": 1.2,
                       "target_yaw_rad": 1.0, "contact_speed_mps": 0}
            self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
            time.sleep(.01)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        intentions = [row for row in rows if row.get("kind") == "control_intention"
                      and row.get("mode") == "TAKEOFF" and row.get("safe_to_arm")]
        self.assertTrue(intentions)
        for row in intentions:
            self.assertEqual(row["vx_flu_mps"], 0)
            self.assertEqual(row["vy_flu_mps"], 0)
            self.assertEqual(row["yaw_rate_ref_rad_s"], 0)
            self.assertGreater(row["vz_flu_mps"], 0)

    def test_buffered_log_preserves_burst_order_and_stop(self):
        self.grounded()
        commands = list(range(1000, 1200))
        for command in commands:
            packet = mavlink_packet(77, struct.pack("<HB", command, 0), 143)
            self.mav.sendto(packet, ("127.0.0.1", self.runner_port))
            time.sleep(0.001)
        path = self.root / "companion_240.jsonl"
        deadline = time.monotonic() + 3
        received = []
        while time.monotonic() < deadline:
            received = [row["command"] for row in recorded_rows(path)
                        if row.get("kind") == "command_ack"]
            if len(received) >= len(commands):
                break
            time.sleep(0.01)
        self.assertEqual(received, commands)
        self.stop_runner()
        self.assertEqual(self.process.returncode, 0)
        content = path.read_text(encoding="utf-8")
        self.assertTrue(content.endswith("\n"))
        rows = [json.loads(line) for line in content.splitlines()]
        self.assertEqual(rows[0]["kind"], "startup")
        self.assertEqual(rows[-1]["kind"], "stop")
        self.assertFalse(any(row["kind"] in ("imu_input", "attitude_input") for row in rows))
        self.assertEqual([row["command"] for row in rows if row.get("kind") == "command_ack"], commands)

    @unittest.skipUnless(hasattr(os, "mkfifo"), "POSIX FIFO required")
    def test_camera_metadata_read_does_not_stall_navigation(self):
        self.grounded()
        path = self.root / "camera_240.json"
        os.mkfifo(path)
        descriptor = os.open(path, os.O_RDWR | os.O_NONBLOCK)

        def release():
            nonlocal descriptor
            if descriptor is None:
                return
            metadata = json.dumps({"frame_seq": 1, "sim_time_us": 1000000}) + "\n"
            replacement = self.root / "camera_240.ready"
            replacement.write_text(metadata, encoding="utf-8")
            os.replace(replacement, path)
            os.write(descriptor, metadata.encode("utf-8"))
            os.close(descriptor)
            descriptor = None

        self.addCleanup(release)
        try:
            deadline = time.monotonic() + 0.8
            count = 0
            while time.monotonic() < deadline:
                self.send_heartbeat()
                self.send_landed()
                row = self.receive_status(timeout=0.3)
                self.assertTrue(row["landed"] and row["heartbeat_fresh"])
                count += 1
            self.assertGreaterEqual(count, 15)
        finally:
            release()

    def test_attitude_and_acceleration_share_imu_epoch(self):
        self.grounded()
        started = time.monotonic()
        while time.monotonic() - started < 9.2:
            self.send_heartbeat()
            self.send_landed()
            stamp = 1_000_000 + int((time.monotonic() - started) * 1e6)
            self.send_sensors(stamp)
            time.sleep(0.01)
        source = (stamp // 1000 + 101) * 1000

        def send_sample(imu_stamp, attitude_stamp, yaw, acceleration_x=0, yaw_rate=1):
            attitude = struct.pack("<Iffffff", attitude_stamp // 1000, 0, 0, yaw, 0, 0, yaw_rate)
            self.mav.sendto(mavlink_packet(30, attitude, 39), ("127.0.0.1", self.runner_port))
            imu = struct.pack("<Q13fH", imu_stamp, acceleration_x, 0, -9.80665, 0, 0, yaw_rate, 0, 0, 0,
                              1013.25, 0, 0, 20, 0xFFFF)
            self.mav.sendto(mavlink_packet(105, imu, 93), ("127.0.0.1", self.runner_port))
            height = {"schema": 1, "kind": "height_assist", "source": "SIM_HEIGHT_ASSIST",
                      "vehicle": 240, "sim_time_us": imu_stamp, "z_world_m": 0.516}
            self.mav.sendto(json.dumps(height).encode("utf-8"), ("127.0.0.1", 16240))

        def expect_yaw(expected, imu_stamp):
            deadline = time.monotonic() + 1
            estimates = []
            while time.monotonic() < deadline:
                rows = recorded_rows(self.root / "companion_240.jsonl")
                marker = next((index for index, row in enumerate(rows)
                               if row.get("kind") == "imu_input" and row["time_usec"] == imu_stamp), None)
                estimates = [row for row in rows[marker + 1:] if row.get("kind") == "estimate"] \
                    if marker is not None else []
                if estimates and abs(estimates[-1]["yaw_rad"] - expected) < 1e-6:
                    return estimates[-1]
                time.sleep(0.01)
            self.fail(f"Expected yaw {expected} after IMU {imu_stamp}, latest: "
                      f"{estimates[-1] if estimates else None}")

        # 与 warmup 末帧间隔超过重锚阈值：本条只重建陀螺仪锚点、不产生增量，世界航向保持 0。
        send_sample(source, source, 0)
        expect_yaw(0.0, source)
        send_sample(source + 20_000, source, 0)
        expect_yaw(-0.02, source + 20_000)
        send_sample(source + 30_000, source - 1000, 1)
        expect_yaw(-0.03, source + 30_000)
        self.send_heartbeat(armed=True)
        self.send_landed(on_ground=False)
        self.receive_status(lambda row: row["armed"] and not row["landed"])
        send_sample(source + 40_000, source, 0, acceleration_x=1)
        before = expect_yaw(-0.04, source + 40_000)
        target_stamp = before["sim_time_us"] + 50_000
        height = {"schema": 1, "kind": "height_assist", "source": "SIM_HEIGHT_ASSIST",
                  "vehicle": 240, "sim_time_us": target_stamp, "z_world_m": 0.516}
        self.mav.sendto(json.dumps(height).encode("utf-8"), ("127.0.0.1", 16240))
        deadline = time.monotonic() + 1
        after = None
        while time.monotonic() < deadline:
            after = next((row for row in reversed(recorded_rows(self.root / "companion_240.jsonl"))
                          if row.get("kind") == "estimate" and row["sim_time_us"] >= target_stamp), None)
            if after:
                break
            time.sleep(0.01)
        self.assertIsNotNone(after)
        delta_x, delta_y = after["vx_mps"] - before["vx_mps"], after["vy_mps"] - before["vy_mps"]
        self.assertAlmostEqual(math.hypot(delta_x, delta_y), 0.05, delta=1e-6)
        self.assertAlmostEqual(delta_y, math.sin(-0.04) * 0.05, delta=1e-6,
                               msg="IMU acceleration used previous yaw")
        self.assertAlmostEqual(delta_x, math.cos(-0.04) * 0.05, delta=1e-6)
        inputs = [row for row in recorded_rows(self.root / "companion_240.jsonl")
                  if row.get("kind") == "imu_input" and row["time_usec"] == source + 40_000]
        self.assertEqual(len(inputs), 1)
        self.assertEqual(inputs[0]["fields_updated"], 0xFFFF)
        self.assertEqual(inputs[0]["acceleration_frd_mps2"][0], 1)
        self.assertEqual(inputs[0]["body_rate_frd_radps"], [0, 0, 1])
        self.assertGreater(inputs[0]["receive_wall_us"], 0)
        attitudes = [row for row in recorded_rows(self.root / "companion_240.jsonl")
                     if row.get("kind") == "attitude_input" and row["time_boot_ms"] == source // 1000]
        self.assertEqual(attitudes[-1]["rpy_frd_rad"], [0, 0, 0])
        yaw_inputs = [row for row in recorded_rows(self.root / "companion_240.jsonl")
                      if row.get("kind") == "gyro_yaw_input"]
        self.assertTrue(yaw_inputs)
        for row in yaw_inputs:
            self.assertIn("acceleration_valid", row)
            self.assertEqual(len(row["acceleration_enu_mps2"]), 3)
            self.assertGreaterEqual(row["impulse_time_us"], 0)
            self.assertGreaterEqual(row["impulse_uncertainty_mps"], 0.0)
        # 后半段角速度归零：梯形积分把 1→0 的过渡段算成 -0.005，世界航向停在 -0.045，
        # 之后的 PX4 绝对航向重置或渐变都不再带动它。
        send_sample(source + 50_000, source + 50_000, 0, yaw_rate=0)
        expect_yaw(-0.045, source + 50_000)
        # 被接受的新时间戳大 yaw 是估计器重置：只抵消原始跳变，世界航向保持连续。
        send_sample(source + 60_000, source + 60_000, 1.5, yaw_rate=0)
        expect_yaw(-0.045, source + 60_000)
        # 姿态时间戳晚于 IMU 曝光，曝光落在重置前后两个姿态之间，仍必须连续。
        send_sample(source + 70_000, source + 80_000, 2.0, yaw_rate=0)
        expect_yaw(-0.045, source + 70_000)
        # 乱序和重复时间戳的大 yaw 不是重置，也不污染重置判定。
        send_sample(source + 90_000, source + 70_000, -1.0, yaw_rate=0)
        expect_yaw(-0.045, source + 90_000)
        send_sample(source + 100_000, source + 80_000, -1.0, yaw_rate=0)
        expect_yaw(-0.045, source + 100_000)
        # 被拒绝的帧之后角速度仍为零，世界航向不随原始 yaw 变化。
        send_sample(source + 110_000, source + 110_000, 2.1, yaw_rate=0)
        expect_yaw(-0.045, source + 110_000)
        # 非有限 yaw 不参与重置判定，随后的有效重置仍保持连续。
        send_sample(source + 120_000, source + 120_000, float("nan"), yaw_rate=0)
        send_sample(source + 130_000, source + 130_000, 3.0, yaw_rate=0)
        expect_yaw(-0.045, source + 130_000)
        # 连续渐变的外部航向参考同样不带动物理航向。
        send_sample(source + 140_000, source + 140_000, 3.01, yaw_rate=0)
        expect_yaw(-0.045, source + 140_000)
        send_sample(source + 150_000, source + 150_000, 3.02, yaw_rate=0)
        expect_yaw(-0.045, source + 150_000)
        send_sample(source + 160_000, source + 160_000, 3.03, yaw_rate=0)
        expect_yaw(-0.045, source + 160_000)

    def test_gazebo_imu_clock_preserves_source_epoch(self):
        self.grounded()
        started = time.monotonic()
        while time.monotonic() - started < 8.4:
            self.send_heartbeat()
            self.send_landed()
            stamp = 1_000_000 + int((time.monotonic() - started) * 1e6)
            self.send_sensors(stamp, stamp + 15_000)
            time.sleep(0.01)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        alignment = [row for row in rows if row.get("kind") == "imu_clock_alignment"]
        self.assertEqual(len(alignment), 1)
        first = alignment[0]
        self.assertEqual(first["clock_domain"], "gazebo")
        self.assertEqual(first["sim_time_us"], first["imu_boot_time_us"])
        self.assertNotEqual(first["sim_time_us"], first["observation_sim_time_us"])
        self.assertLessEqual(abs(first["sim_time_us"] - first["observation_sim_time_us"]), 500_000)
        inputs = [row for row in rows if row.get("kind") == "imu_input" and
                  row["time_usec"] == first["imu_boot_time_us"]]
        self.assertEqual(len(inputs), 1)
        self.assertEqual(inputs[0]["sim_time_us"], first["observation_sim_time_us"])

    def test_stale_heartbeat_cannot_be_refreshed_by_ground_packets(self):
        self.grounded()
        deadline = time.monotonic() + 3.2
        while time.monotonic() < deadline:
            self.send_landed()
            time.sleep(0.05)
        row = self.receive_status(lambda row: row["armed"] and not row["landed"], timeout=0.5)
        self.assertFalse(row["heartbeat_fresh"])
        self.send_heartbeat()
        row = self.receive_status(lambda row: row["heartbeat_fresh"] and not row["armed"])
        self.assertFalse(row["landed"])
        self.send_landed()
        self.receive_status(lambda row: row["landed"])

    def test_arming_invalidates_previous_ground_feedback(self):
        self.grounded()
        self.send_heartbeat(armed=True)
        row = self.receive_status(lambda row: row["armed"])
        self.assertFalse(row["landed"])
        self.assertFalse(row["landed_fresh"])
        self.send_landed(on_ground=False)
        self.receive_status(lambda row: row["landed_fresh"] and not row["landed"])

    def test_native_failsafe_stops_task_and_remains_latched_after_recovery(self):
        self.grounded()
        self.send_heartbeat(armed=True, system_status=5, main_mode=2)
        row = self.receive_status(lambda row: row["unrecoverable"], timeout=1)
        self.assertTrue(row["native_failsafe_active"])
        self.assertTrue(row["native_failsafe_latched"])
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline:
            self.send_heartbeat(armed=True, system_status=5, main_mode=2)
            time.sleep(0.05)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        requests = [row["command"] for row in rows if row.get("kind") == "command_request"]
        self.assertTrue(requests)
        self.assertEqual(set(requests), {"LAND"})
        self.send_heartbeat(armed=True, main_mode=2)
        row = self.receive_status(lambda row: row.get("native_failsafe_active") is False)
        self.assertTrue(row["unrecoverable"])
        self.assertTrue(row["native_failsafe_latched"])

    def test_disarmed_preflight_warning_does_not_latch_task_failure(self):
        self.grounded()
        self.send_heartbeat(system_status=5)
        row = self.receive_status(lambda row: row.get("native_failsafe_active") is True)
        self.assertFalse(row["unrecoverable"])
        self.assertFalse(row["native_failsafe_latched"])

    def send_attitude(self, stamp, roll=0.0, pitch=0.0, system=1):
        attitude = struct.pack("<Iffffff", stamp // 1000, roll, pitch, 0, 0, 0, 0)
        self.mav.sendto(mavlink_packet(30, attitude, 39, system), ("127.0.0.1", self.runner_port))

    def processed_input_rows(self):
        marker = getattr(self, "input_marker", 65000) + 1
        self.input_marker = marker
        self.mav.sendto(mavlink_packet(77, struct.pack("<HB", marker, 0), 143),
                        ("127.0.0.1", self.runner_port))
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            rows = recorded_rows(self.root / "companion_240.jsonl")
            if any(row.get("kind") == "command_ack" and row["command"] == marker for row in rows):
                return rows
            time.sleep(0.005)
        self.fail("Runner did not process the input marker")

    def test_sustained_inversion_requests_land_and_waits_for_native_ground(self):
        self.grounded()
        self.send_heartbeat(armed=True, main_mode=2)
        self.send_landed(on_ground=False)
        self.receive_status(lambda row: row["armed"] and not row["landed"])
        started = time.monotonic()

        def stream(seconds, inverted):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                self.send_heartbeat(armed=True, main_mode=2)
                stamp = 1_000_000 + int((time.monotonic() - started) * 1e6)
                self.send_attitude(stamp, roll=math.pi if inverted else 0)
                time.sleep(0.02)

        stream(0.3, True)
        stream(0.1, False)
        self.assertFalse(any(row.get("kind") == "unrecoverable" for row in self.processed_input_rows()))
        stream(0.7, True)
        row = self.receive_status(lambda row: row["unrecoverable"], timeout=0.5)
        self.assertFalse(row["native_failsafe_latched"])
        self.assertTrue(row["attitude_inverted_latched"])
        stream(0.15, False)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        event = next(index for index, item in enumerate(rows) if item.get("kind") == "unrecoverable")
        self.assertEqual(rows[event]["reason"], "ATTITUDE_INVERTED")
        self.assertEqual(self.disarm_requests(0.3), [])
        rows = recorded_rows(self.root / "companion_240.jsonl")
        requests = [item["command"] for item in rows[event:] if item.get("kind") == "command_request"]
        self.assertTrue(requests)
        self.assertEqual(set(requests), {"LAND"})
        self.assertTrue(self.receive_status()["unrecoverable"])
        disarms = self.disarm_requests(1.1, send_ground=True)
        self.assertTrue(disarms)
        self.assertTrue(all(command == (0.0, 0.0) for command in disarms))

    def test_preflight_and_duplicate_inverted_attitudes_cannot_latch_failure(self):
        self.grounded()
        started = time.monotonic()
        while time.monotonic() - started < 0.65:
            self.send_heartbeat()
            self.send_attitude(1_000_000 + int((time.monotonic() - started) * 1e6), roll=math.pi)
            time.sleep(0.02)
        self.send_heartbeat(armed=True, main_mode=2)
        self.send_landed(on_ground=False)
        for _ in range(35):
            self.send_heartbeat(armed=True, main_mode=2)
            self.send_attitude(2_000_000, roll=math.pi)
            time.sleep(0.02)
        self.assertFalse(any(row.get("kind") == "unrecoverable" for row in self.processed_input_rows()))

    def test_buffered_inverted_history_cannot_replace_live_duration(self):
        self.grounded()
        self.send_heartbeat(armed=True, main_mode=2)
        self.send_landed(on_ground=False)
        for index in range(80):
            self.send_attitude(1_000_000 + index * 20_000, roll=math.pi)
        deadline = time.monotonic() + 0.65
        while time.monotonic() < deadline:
            self.send_heartbeat(armed=True, main_mode=2)
            time.sleep(0.03)
        self.assertFalse(any(row.get("kind") == "unrecoverable" for row in self.processed_input_rows()))
        self.send_attitude(3_000_000)
        self.assertFalse(any(row.get("kind") == "unrecoverable" for row in self.processed_input_rows()))

    def test_arrival_reference_configuration_is_validated(self):
        for reference, minimum, expected in (("radial", 1.2, 0), ("plane", 1.2, 0),
                ("unknown", 1.2, 2), ("plane", 0, 2), ("plane", 4, 2)):
            with self.subTest(reference=reference, minimum=minimum):
                path = self.root / "arrival-map.json"
                path.write_text(json.dumps({"spawns": [{"id": 239, "x": 0, "y": 0, "z": .516}],
                    "walls": [], "team_mission": {"dive_attack": {"arrival_reference": reference,
                        "min_forward_speed_mps": minimum}}}), encoding="utf-8")
                completed = subprocess.run([str(BINARY), "--vehicle", "239", "--map", str(path),
                    "--config", str(self.root / "config.json"), "--runtime", str(self.root / "arrival"),
                    "--duration", "0.03"], capture_output=True, text=True, timeout=3)
                self.assertEqual(completed.returncode, expected, completed.stderr)

    def test_armed_feedback_gap_latches_even_when_queued_heartbeat_is_healthy(self):
        self.grounded()
        self.send_heartbeat(armed=True)
        self.send_landed(on_ground=False)
        self.receive_status(lambda row: row["armed"] and not row["landed"])
        self.process.send_signal(signal.SIGSTOP)
        try:
            deadline = time.monotonic() + 3.2
            while time.monotonic() < deadline:
                self.send_heartbeat(armed=True)
                time.sleep(0.1)
        finally:
            self.process.send_signal(signal.SIGCONT)
        row = self.receive_status(lambda row: row["unrecoverable"], timeout=1)
        self.assertTrue(row["heartbeat_gap_latched"])
        self.assertFalse(row["native_failsafe_latched"])
        self.send_heartbeat(armed=True)
        row = self.receive_status(lambda row: row["heartbeat_fresh"])
        self.assertTrue(row["unrecoverable"])
        self.assertTrue(row["heartbeat_gap_latched"])

    def test_short_setpoint_gap_latches_with_healthy_queued_heartbeats(self):
        self.grounded()
        started = time.monotonic()
        setpoint_seen = False
        while time.monotonic() - started < 11:
            self.send_heartbeat(armed=True)
            self.send_landed(on_ground=False)
            self.send_sensors(1_000_000 + int((time.monotonic() - started) * 1e6))
            try:
                packet = self.mav.recv(16384)
                message_id = int.from_bytes(packet[7:10], "little") if packet[0] == 0xFD else packet[5]
                setpoint_seen = setpoint_seen or message_id in (82, 84)
            except socket.timeout:
                pass
            if setpoint_seen:
                break
            time.sleep(0.01)
        self.assertTrue(setpoint_seen, "Runner never sent an OFFBOARD setpoint before the pause")
        self.process.send_signal(signal.SIGSTOP)
        try:
            deadline = time.monotonic() + 0.8
            while time.monotonic() < deadline:
                self.send_heartbeat(armed=True)
                time.sleep(0.05)
        finally:
            self.process.send_signal(signal.SIGCONT)
        row = self.receive_status(lambda row: row["unrecoverable"], timeout=1)
        self.assertTrue(row["setpoint_gap_latched"])
        self.assertFalse(row["heartbeat_gap_latched"])
        self.assertFalse(row["native_failsafe_latched"])
        deadline = time.monotonic() + 1.1
        while time.monotonic() < deadline:
            self.send_heartbeat(armed=True)
            self.send_landed(on_ground=False)
            self.send_sensors(1_000_000 + int((time.monotonic() - started) * 1e6))
            time.sleep(0.02)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        event = next(index for index, item in enumerate(rows) if item.get("kind") == "unrecoverable")
        self.assertEqual(rows[event]["reason"], "OFFBOARD_STREAM_GAP")
        requests = [item["command"] for item in rows[event:] if item.get("kind") == "command_request"]
        self.assertTrue(requests)
        self.assertEqual(set(requests), {"LAND"})

    def test_grounded_member_in_abort_return_enters_native_recovery(self):
        for index in range(32):
            stamp = 1000000 + index * 50000
            self.send_heartbeat(armed=True)
            self.send_landed()
            height = {"schema": 1, "kind": "height_assist", "source": "SIM_HEIGHT_ASSIST",
                      "vehicle": 240, "sim_time_us": stamp, "z_world_m": 0.516}
            self.mav.sendto(json.dumps(height).encode("utf-8"), ("127.0.0.1", 16240))
            command = {"kind": "team_command", "vehicle": 240, "sequence": index + 1,
                       "sim_time_us": stamp, "phase": "ABORT_RETURN", "disarm": False,
                       "target_x_m": 2, "target_y_m": 0, "target_z_m": 1.5,
                       "target_yaw_rad": 0, "contact_speed_mps": 0}
            self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
            time.sleep(0.04)
        row = self.receive_status(lambda row: row["unrecoverable"], timeout=0.5)
        self.assertFalse(row["native_failsafe_latched"])
        rows = recorded_rows(self.root / "companion_240.jsonl")
        event = next(row for row in rows if row.get("kind") == "unrecoverable")
        self.assertEqual(event["phase"], "ABORT_RETURN")
        self.assertTrue(event["down"])

    def test_other_vehicle_and_component_cannot_replace_feedback(self):
        self.grounded()
        self.send_heartbeat(armed=True)
        self.send_landed(on_ground=False)
        self.receive_status(lambda row: row["armed"] and not row["landed"])
        for _ in range(10):
            self.send_heartbeat(system=2)
            self.send_landed(system=2)
            self.send_heartbeat(component=42)
            self.send_landed(component=42)
            time.sleep(0.01)
        for _ in range(20):
            row = self.receive_status()
            self.assertTrue(row["armed"])
            self.assertFalse(row["landed"])

    def disarm_requests(self, seconds, send_ground=False):
        requests = []
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.send_heartbeat(armed=True)
            if send_ground:
                self.send_landed()
            try:
                packet = self.mav.recv(16384)
            except socket.timeout:
                continue
            if packet[0] == 0xFD:
                message_id, payload = int.from_bytes(packet[7:10], "little"), packet[10:10 + packet[1]]
            elif packet[0] == 0xFE:
                message_id, payload = packet[5], packet[6:6 + packet[1]]
            else:
                continue
            if message_id == 76 and int.from_bytes(payload[28:30], "little") == 400:
                requests.append(struct.unpack_from("<ff", payload.ljust(33, b"\0")))
        return requests

    def test_team_disarm_requires_current_ground_feedback_without_imu(self):
        self.send_heartbeat(armed=True)
        self.send_landed()
        self.receive_status(lambda row: row["armed"] and row["landed"])
        self.disarm_requests(0.7)
        command = {"kind": "team_command", "vehicle": 240, "sequence": 1,
                   "sim_time_us": 0, "phase": "LAND_ALL", "disarm": True,
                   "target_x_m": 0, "target_y_m": 0, "target_z_m": 0.5,
                   "target_yaw_rad": 0, "contact_speed_mps": 0}
        self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
        self.assertEqual(self.disarm_requests(0.6), [])
        command["sequence"] = 2
        self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
        self.assertEqual(self.disarm_requests(0.7, send_ground=True), [(0.0, 0.0)])

    def test_abort_mission_while_holding_stops_arm_retries(self):
        started = time.monotonic()
        sequence = 0

        def pump(phase):
            nonlocal sequence
            sequence += 1
            stamp = 1000000 + int((time.monotonic() - started) * 1e6)
            self.send_heartbeat()
            self.send_landed()
            self.send_sensors(stamp)
            command = {"kind": "team_command", "vehicle": 240, "sequence": sequence,
                       "sim_time_us": stamp, "phase": "TAKEOFF" if phase == "TAKEOFF" else "HOLD",
                       "mission_phase": phase, "disarm": False,
                       "target_x_m": 0, "target_y_m": 0, "target_z_m": 1.5,
                       "target_yaw_rad": 0, "contact_speed_mps": 0}
            self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
            time.sleep(0.02)

        path = self.root / "companion_240.jsonl"
        while time.monotonic() - started < 11:
            pump("TAKEOFF")
            rows = recorded_rows(path)
            arms = [row for row in rows if row.get("kind") == "command_request" and row.get("command") == "ARM"]
            if arms:
                break
        else:
            self.fail("Mock sensor stream never became ready for an arm request")
        baseline = len(arms)
        deadline = time.monotonic() + 1.4
        while time.monotonic() < deadline:
            pump("ABORT_RETURN")
        rows = recorded_rows(path)
        arms = [row for row in rows if row.get("kind") == "command_request" and row.get("command") == "ARM"]
        self.assertEqual(len(arms), baseline)

    def test_flow_input_recording_default_off(self):
        self.grounded()
        started = time.monotonic()
        stamp = 1_000_000
        while time.monotonic() - started < 0.5:
            self.send_sensors(stamp)
            stamp += 20000
            time.sleep(0.01)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        fusion_rows = [row for row in rows if row.get("kind") == "fusion"
                       and row.get("sensor_kind") == "optical_flow"]
        self.assertTrue(fusion_rows)
        # 光流融合事件始终携带新息幅度；未计算 NIS 时写 null。
        for row in fusion_rows:
            self.assertIn("norm_mps", row)
            self.assertIn("nis", row)
        self.assertFalse(any(row.get("kind") == "flow_input" for row in rows))

    def test_flow_input_recording_opt_in(self):
        self.grounded()
        started = time.monotonic()
        stamp = 1_000_000
        zero_stamps = []
        while time.monotonic() - started < 0.4:
            zero_stamps.append(stamp)
            self.send_sensors(stamp)
            stamp += 20000
            time.sleep(0.01)
        time.sleep(0.05)
        large_stamp = stamp
        self.send_imu_attitude(large_stamp)
        time.sleep(0.05)
        self.send_flow(large_stamp, vx=4.0)
        time.sleep(0.1)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        flow_rows = [row for row in rows if row.get("kind") == "flow_input"]
        self.assertTrue(flow_rows)
        for row in flow_rows:
            self.assertEqual(row["sensor_kind"], "optical_flow")
            self.assertGreater(row["receive_wall_us"], 0)
            self.assertEqual(row["raw"]["kind"], "optical_flow")
            self.assertEqual(row["raw"]["schema"], 1)
            self.assertEqual(row["raw"]["vehicle"], 240)
            self.assertEqual(row["raw"]["sim_time_us"], row["sim_time_us"])
            self.assertEqual(row["raw"]["vx_body_mps"], row["vx_body_mps"])
            self.assertEqual(row["raw"]["quality"], row["quality"])
            for side in ("before", "after"):
                self.assertEqual(len(row[side]["covariance"]), 49)
                self.assertEqual(len(row[side]["pose_m_rad"]), 6)
                self.assertEqual(len(row[side]["velocity_enu_mps"]), 3)
                for key in ("xy_valid", "flow_valid", "xy_structural_valid", "z_valid"):
                    self.assertIn(key, row[side])
            for key in ("accepted", "gated", "stale", "reason", "innovation_norm_mps", "innovation_nis"):
                self.assertIn(key, row)
        zero_rows = [row for row in flow_rows if row["sim_time_us"] in set(zero_stamps)]
        self.assertTrue(zero_rows)
        for row in zero_rows:
            self.assertEqual(row["vx_body_mps"], 0)
            self.assertEqual(row["variance_m2s2"], 0.001)
            self.assertLess(row["innovation_norm_mps"], 0.5)
        # 注入的单帧 4 m/s 光流相对零速预测应被门控拒绝，日志须保留真实新息幅度。
        large_rows = [row for row in flow_rows if row["sim_time_us"] == large_stamp]
        self.assertEqual(len(large_rows), 1)
        large = large_rows[0]
        self.assertTrue(large["gated"])
        self.assertFalse(large["accepted"])
        self.assertEqual(large["reason"], "flow_innovation_gated")
        self.assertGreater(large["innovation_norm_mps"], 3.0)
        self.assertLess(large["innovation_norm_mps"], 4.5)
        # 诊断行与既有融合事件必须描述同一帧。
        fusion_by_stamp = {row["sim_time_us"]: row for row in rows
                           if row.get("kind") == "fusion" and row.get("sensor_kind") == "optical_flow"}
        for row in flow_rows:
            paired = fusion_by_stamp.get(row["sim_time_us"])
            self.assertIsNotNone(paired)
            self.assertEqual(paired["reason"], row["reason"])
            self.assertEqual(paired["gated"], row["gated"])
            self.assertEqual(paired["norm_mps"], row["innovation_norm_mps"])
            self.assertEqual(paired["nis"], row["innovation_nis"])

    def test_tof_height_input_recording_default_off(self):
        self.grounded()
        started = time.monotonic()
        stamp = 1_000_000
        while time.monotonic() - started < 0.5:
            self.send_imu_attitude(stamp)
            self.send_height(stamp)
            for sensor in range(3):
                self.send_tof(stamp, sensor=sensor)
            stamp += 20000
            time.sleep(0.01)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        self.assertTrue([row for row in rows if row.get("kind") == "fusion"
                         and row.get("sensor_kind") == "tof"])
        self.assertTrue([row for row in rows if row.get("kind") == "fusion"
                         and row.get("sensor_kind") == "height_assist"])
        self.assertFalse(any(row.get("kind") == "tof_input" for row in rows))
        self.assertFalse(any(row.get("kind") == "height_input" for row in rows))

    def test_tof_height_input_recording_opt_in(self):
        started = time.monotonic()
        sequence = 0

        def pump(phase):
            nonlocal sequence
            sequence += 1
            stamp = 1_000_000 + int((time.monotonic() - started) * 1e6)
            self.send_heartbeat()
            self.send_landed()
            self.send_imu_attitude(stamp)
            self.send_height(stamp)
            self.send_flow(stamp)
            for sensor in range(3):
                self.send_tof(stamp, sensor=sensor, distance=1.0 + 0.1 * sensor)
            command = {"kind": "team_command", "vehicle": 240, "sequence": sequence,
                       "sim_time_us": stamp, "phase": phase, "mission_phase": phase,
                       "disarm": False, "target_x_m": 0, "target_y_m": 0, "target_z_m": 1.5,
                       "target_yaw_rad": 0, "contact_speed_mps": 0}
            self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
            time.sleep(0.02)

        # 陀螺航向源有 8 s 暖机门；先在非 LAND_ALL 阶段供数，再切到 LAND_ALL 验证两条记录路径。
        deadline = time.monotonic() + 8.8
        while time.monotonic() < deadline:
            pump("TAKEOFF")
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            pump("LAND_ALL")
        time.sleep(0.1)
        # 同一传感器同一测量时刻只允许一条记录：重复帧被待融合队列拒绝。
        duplicate_stamp = 1_000_000 + int((time.monotonic() - started) * 1e6) + 200000
        self.send_tof(duplicate_stamp, sensor=0)
        time.sleep(0.05)
        self.send_tof(duplicate_stamp, sensor=0)
        time.sleep(0.1)
        rows = recorded_rows(self.root / "companion_240.jsonl")
        inputs = [row for row in rows if "input_sequence" in row]
        by_kind = {}
        for row in inputs:
            by_kind.setdefault(row["kind"], []).append(row)
        self.assertEqual(set(by_kind),
                         {"flow_input", "gyro_yaw_input", "tof_input", "height_input"})
        # 序号在 Estimator 调用入口取号：文件顺序即调用顺序，严格递增且唯一。
        sequences = [row["input_sequence"] for row in inputs]
        self.assertTrue(all(isinstance(value, int) and value > 0 for value in sequences))
        self.assertEqual(sequences, sorted(sequences))
        self.assertEqual(len(sequences), len(set(sequences)))
        processed = [row["processing_wall_us"] for row in inputs]
        self.assertTrue(all(value and value > 0 for value in processed))
        self.assertEqual(processed, sorted(processed))
        tof_rows = by_kind["tof_input"]
        # 非 LAND_ALL 与 LAND_ALL 阶段都记录，且两开关同时开启时每帧仍只有一行。
        phases = {row["team_command"].get("mission_phase") for row in tof_rows}
        self.assertIn("TAKEOFF", phases)
        self.assertIn("LAND_ALL", phases)
        pairs = [(row["sensor"], row["sim_time_us"]) for row in tof_rows]
        self.assertEqual(len(pairs), len(set(pairs)))
        for row in tof_rows:
            self.assertEqual(row["sensor_kind"], "tof")
            self.assertTrue(row["fusion_called"])
            self.assertEqual(row["raw"]["kind"], "tof")
            self.assertEqual(row["raw"]["vehicle"], 240)
            self.assertEqual(row["raw"]["sensor"], row["sensor"])
            self.assertEqual(row["raw"]["sim_time_us"], row["sim_time_us"])
            self.assertEqual(len(row["raw"]["distance_m"]), 64)
            self.assertEqual(row["distance_m"], row["raw"]["distance_m"])
            self.assertEqual(row["valid"], [1] * 64)
            self.assertAlmostEqual(row["distance_m"][0], 1.0 + 0.1 * row["sensor"])
            self.assertTrue(row["recv_wall_us"])
            self.assertLessEqual(row["recv_wall_us"], row["receive_wall_us"])
            self.assertTrue(row["receive_wall_us"])
            self.assertLessEqual(row["receive_wall_us"], row["submit_wall_us"])
            self.assertLessEqual(row["submit_wall_us"], row["processing_wall_us"])
            self.assertGreaterEqual(row["processing_wall_us"], row["receive_wall_us"])
            for side in ("estimate_before", "estimate_after"):
                self.assertEqual(len(row[side]["covariance"]), 49)
                self.assertEqual(len(row[side]["pose_m_rad"]), 6)
                self.assertEqual(len(row[side]["velocity_enu_mps"]), 3)
                for key in ("xy_valid", "flow_valid", "xy_structural_valid", "z_valid"):
                    self.assertIn(key, row[side])
            self.assertLessEqual(row["estimate_before"]["sim_time_us"],
                                 row["estimate_after"]["sim_time_us"])
            self.assertGreaterEqual(row["estimate_after"]["sim_time_us"], row["sim_time_us"])
            for key in ("accepted", "gated", "stale", "degenerate", "inliers", "reason",
                        "residual_rms_m", "fit_rank", "fit_translation_m", "fit_yaw_rad",
                        "fit_dx_m", "fit_dy_m", "support_initial", "support_retained",
                        "bounded_recovery_requested", "recovery_gate"):
                self.assertIn(key, row)
        for row in by_kind["height_input"]:
            self.assertEqual(row["sensor_kind"], "height_assist")
            self.assertTrue(row["fusion_called"])
            self.assertEqual(row["raw"]["kind"], "height_assist")
            self.assertEqual(row["raw"]["sim_time_us"], row["sim_time_us"])
            self.assertEqual(row["z_world_m"], row["raw"]["z_world_m"])
            self.assertEqual(row["source"], "ESTIMATE")
            self.assertEqual(row["measurement_source"], "SIM_HEIGHT_ASSIST")
            self.assertEqual(row["raw"]["source"], "SIM_HEIGHT_ASSIST")
            self.assertTrue(row["accepted"])
            self.assertEqual(row["reason"], "SIM_HEIGHT_ASSIST")
            self.assertIn("innovation_norm_m", row)
            self.assertGreaterEqual(row["processing_wall_us"], row["receive_wall_us"])
            for side in ("before", "after"):
                self.assertEqual(len(row[side]["covariance"]), 49)
                self.assertEqual(len(row[side]["pose_m_rad"]), 6)
                self.assertEqual(len(row[side]["velocity_enu_mps"]), 3)
            self.assertLessEqual(row["before"]["sim_time_us"], row["after"]["sim_time_us"])
            self.assertGreaterEqual(row["after"]["sim_time_us"], row["sim_time_us"])
        for row in by_kind["flow_input"]:
            self.assertEqual(row["sensor_kind"], "optical_flow")
            self.assertEqual(row["raw"]["kind"], "optical_flow")
            self.assertGreaterEqual(row["processing_wall_us"], row["receive_wall_us"])
        for row in by_kind["gyro_yaw_input"]:
            self.assertGreater(row["processing_wall_us"], 0)
            self.assertIn("source_us", row)
        duplicate_rows = [row for row in tof_rows if row["sim_time_us"] == duplicate_stamp]
        self.assertEqual(len(duplicate_rows), 1)

    def test_imu_impulse_annotation_uses_stable_event_stamp(self):
        self.stop_runner()
        path = self.root / "map.json"
        config = json.loads(path.read_text(encoding="utf-8"))
        config["team_mission"] = {"visual_contact": True}
        path.write_text(json.dumps(config), encoding="utf-8")
        self.process = subprocess.Popen([
            str(BINARY), "--offboard", "--arm", "--vehicle", "240", "--map", str(path),
            "--config", str(self.root / "config.json"), "--runtime", str(self.root),
            "--mavlink-local-port", str(self.runner_port),
            "--mavlink-remote-port", str(self.mav.getsockname()[1])],
            stdout=subprocess.DEVNULL, stderr=self.errors,
            env={**os.environ, "DRONE_RECORD_IMU_INPUT": "1", "DRONE_RECORD_FLOW_INPUT": "0"})
        started = time.monotonic()

        def pump():
            self.send_heartbeat()
            self.send_landed()
            self.send_sensors(1_000_000 + int((time.monotonic() - started) * 1e6))
            time.sleep(0.01)

        # 陀螺航向源在前 8 s 内不输出 gyro_yaw_input，先暖机。
        while time.monotonic() - started < 9.2:
            pump()
        impact_stamp = 1_000_000 + int((time.monotonic() - started) * 1e6)
        command = {"kind": "team_command", "vehicle": 240, "sequence": 1,
                   "sim_time_us": impact_stamp, "phase": "CONTACT", "mission_phase": "CONTACT",
                   "active_vehicle": 240, "target_x_m": 1.0, "target_y_m": 0.0, "target_z_m": 0.6,
                   "target_yaw_rad": 0.0, "contact_speed_mps": 0.18}
        self.mav.sendto(json.dumps(command).encode("utf-8"), ("127.0.0.1", 18240))
        pressure = {"kind": "armor_pressure", "source": "SIM_ARMOR_PRESSURE_SENSOR", "vehicle": 240,
                    "sim_time_us": impact_stamp, "pressed": True, "qualified": True,
                    "force_n": 300.0, "sequence": 1}
        self.mav.sendto(json.dumps(pressure).encode("utf-8"), ("127.0.0.1", 19240))
        time.sleep(0.1)
        while time.monotonic() - started < 10.3:
            pump()
        rows = recorded_rows(self.root / "companion_240.jsonl")
        impacts = [row for row in rows if row.get("kind") == "impact"]
        self.assertTrue(impacts)
        self.assertEqual(impacts[0]["sim_time_us"], impact_stamp)
        yaw_rows = [row for row in rows if row.get("kind") == "gyro_yaw_input"]
        # 附加窗口按本 IMU 样本时间判定，行内的 mapped_us 即 sample.sim_time_us。
        inside = [row for row in yaw_rows
                  if impact_stamp <= row["mapped_us"] <= impact_stamp + 400_000]
        later = [row for row in yaw_rows if row["mapped_us"] > impact_stamp + 600_000]
        self.assertTrue(inside)
        for row in inside:
            self.assertEqual(row["impulse_time_us"], impact_stamp)
            self.assertEqual(row["impulse_uncertainty_mps"], 0.18)
        self.assertTrue(later)
        for row in later:
            self.assertEqual(row["impulse_time_us"], 0)
            self.assertEqual(row["impulse_uncertainty_mps"], 0.0)

    def test_imu_acceleration_yaw_dependent_contract(self):
        """加速度随航向契约：仅当加速度有效时给出参考航向与随航向旋转的分量。"""
        self.grounded()
        started = time.monotonic()
        armed = False

        def current_stamp():
            return 1_000_000 + int((time.monotonic() - started) * 1e6)

        def pump():
            self.send_heartbeat(armed=armed)
            self.send_landed(on_ground=not armed)
            self.send_sensors(current_stamp())
            time.sleep(0.01)

        def recorded(kind):
            return [row for row in recorded_rows(self.root / "companion_240.jsonl")
                    if row.get("kind") == kind]

        # 未解锁静置：静态偏置需要 ≥80 个样本且经过 >0.8 s，陀螺航向源另有 8 s 暖机门。
        deadline = time.monotonic() + 10.5
        while time.monotonic() < deadline:
            pump()
        self.assertTrue(any(row.get("imu_bias_ready")
                            for row in recorded_rows(self.root / "companion_240.jsonl")),
                        "static IMU bias did not become ready during the unarmed warmup")
        unarmed_until = current_stamp()

        # 解锁后仍静置：比力只剩重力，去掉偏置后的平移加速度接近零。
        armed = True
        self.send_heartbeat(armed=True)
        self.send_landed(on_ground=False)
        self.receive_status(lambda row: row["armed"] and not row["landed"])
        armed_from = current_stamp()
        deadline = time.monotonic() + 0.6
        while time.monotonic() < deadline:
            pump()

        # 合格压力确认命中当前撞击机：本机测量扰动在 400 ms 内屏蔽加速度。
        contact_stamp = current_stamp()
        self.mav.sendto(json.dumps({
            "kind": "team_command", "vehicle": 240, "sequence": 1, "sim_time_us": contact_stamp,
            "phase": "CONTACT", "mission_phase": "CONTACT", "active_vehicle": 240,
            "target_x_m": 0.0, "target_y_m": 0.0, "target_z_m": 0.6, "target_yaw_rad": 0.0,
            "contact_speed_mps": 0.18}).encode("utf-8"), ("127.0.0.1", 18240))
        time.sleep(0.05)
        mask_stamp = current_stamp()
        self.mav.sendto(json.dumps({
            "kind": "armor_pressure", "source": "SIM_ARMOR_PRESSURE_SENSOR", "vehicle": 240,
            "sim_time_us": mask_stamp, "pressed": True, "qualified": True, "force_n": 300.0,
            "sequence": 1}).encode("utf-8"), ("127.0.0.1", 19240))
        deadline = time.monotonic() + 0.9
        while time.monotonic() < deadline:
            pump()

        rows = recorded("gyro_yaw_input")
        self.assertTrue(rows, "runner did not record gyro_yaw_input rows")

        # 契约不变量：bool 与 optional 一致，null 只在加速度无效时出现。
        for row in rows:
            self.assertIn("acceleration_yaw_dependent", row)
            self.assertEqual(row["acceleration_yaw_dependent"], row["acceleration_valid"])
            if row["acceleration_valid"]:
                reference = row["acceleration_reference_yaw_rad"]
                self.assertIsInstance(reference, (int, float))
                self.assertFalse(isinstance(reference, bool))
                self.assertTrue(math.isfinite(reference))
                self.assertEqual(len(row["acceleration_rotating_enu_mps2"]), 3)
            else:
                self.assertIsNone(row["acceleration_reference_yaw_rad"])
                self.assertIsNone(row["acceleration_rotating_enu_mps2"])

        # 未解锁：有行但不携带可选加速度分量。
        unarmed_rows = [row for row in rows if row["mapped_us"] <= unarmed_until]
        self.assertTrue(unarmed_rows, "no gyro_yaw_input rows before arming")
        for row in unarmed_rows:
            self.assertFalse(row["acceleration_valid"])

        # 解锁且静置：参考航向下只剩重力，去掉偏置后的平移加速度接近零。
        valid_rows = [row for row in rows if row["acceleration_valid"]
                      and armed_from + 50_000 <= row["mapped_us"] <= mask_stamp - 50_000]
        self.assertTrue(valid_rows, "no valid acceleration rows between arming and the contact")
        for row in valid_rows:
            rotating = row["acceleration_rotating_enu_mps2"]
            self.assertAlmostEqual(rotating[0], 0.0, delta=1e-3)
            self.assertAlmostEqual(rotating[1], 0.0, delta=1e-3)
            self.assertAlmostEqual(rotating[2], 9.80665, delta=1e-3)
            self.assertLess(math.sqrt(sum(value * value
                                          for value in row["acceleration_enu_mps2"])), 1e-3)

        # 命中后的 400 ms 屏蔽窗：加速度无效，可选分量必须为 null。
        masked_rows = [row for row in rows
                       if mask_stamp + 20_000 <= row["mapped_us"] <= mask_stamp + 380_000]
        self.assertTrue(masked_rows, "no gyro_yaw_input rows inside the contact mask window")
        for row in masked_rows:
            self.assertFalse(row["acceleration_valid"])
            self.assertFalse(row["acceleration_yaw_dependent"])
            self.assertIsNone(row["acceleration_reference_yaw_rad"])
            self.assertIsNone(row["acceleration_rotating_enu_mps2"])

        # 屏蔽窗结束后恢复有效并重新携带可选分量。
        recovered = [row for row in rows if row["mapped_us"] >= mask_stamp + 500_000]
        self.assertTrue(recovered, "acceleration did not recover after the mask window")
        for row in recovered:
            self.assertTrue(row["acceleration_valid"])
            self.assertTrue(row["acceleration_yaw_dependent"])


if __name__ == "__main__":
    unittest.main()
