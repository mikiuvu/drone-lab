"""Regression test for the asynchronous color-camera publish path.

Publishes fixed gz-transport images to a real ``sensor_gateway`` process and
reads its UDP depth observations. ``runtime/camera_0.ppm.tmp`` is a FIFO owned
by this test: the first large frame blocks inside the real PPM write until the
test opens the read side, while ToF callbacks must keep running and the latest
slot must retain only the newest color frame.

The output root must be a new directory on a Linux filesystem; FIFOs are not
supported on the Windows drive mount. Nothing under the root is deleted
automatically. Requires ``gz.transport13`` and ``gz.msgs10`` in ``python3``.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

from gz.msgs10 import image_pb2 as ip
from gz.transport13 import Node

TOF_TOPIC = "/fixture/vehicle_{i}/tof_{s}/depth_image"
CAMERA_TOPIC = "/fixture/vehicle_{i}/camera/image"

WARM_STAMP_US = 1_000_000
BLOCK_STAMP_US = 2_000_000
REPLACED_STAMP_US = 2_100_000
FINAL_STAMP_US = 2_200_000

BLOCK_WIDTH = 1280
BLOCK_HEIGHT = 720
SMALL_SIDE = 8
FINAL_VALUE = 0x20

TOF_WINDOW_S = 0.8
TOF_MIN_SAMPLES = 5

checks: list[dict] = []
lock = threading.Lock()
tof_samples: list[dict] = []
decode_errors: list[str] = []


class ArmAbort(RuntimeError):
    """Terminate the arm when a precondition is not met."""

    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


def check(name: str, ok: bool, detail=None) -> bool:
    entry = {"name": name, "ok": bool(ok), "detail": detail}
    checks.append(entry)
    suffix = "" if detail is None else f" ({detail})"
    print(("ok   " if ok else "FAIL ") + name + suffix)
    return ok


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def monotonic_us() -> int:
    return int(time.monotonic() * 1_000_000)


def solid_rgb(width: int, height: int, value: int) -> bytes:
    return bytes((value,) * (width * height * 3))


def color_message(width: int, height: int, value: int, stamp_us: int) -> ip.Image:
    message = ip.Image()
    message.width = width
    message.height = height
    message.step = width * 3
    message.pixel_format_type = ip.RGB_INT8
    message.data = solid_rgb(width, height, value)
    message.header.stamp.sec = stamp_us // 1_000_000
    message.header.stamp.nsec = (stamp_us % 1_000_000) * 1000
    return message


def depth_message(stamp_us: int, base_m: float) -> ip.Image:
    data = b"".join(struct.pack("<f", base_m + 0.01 * index) for index in range(64))
    message = ip.Image()
    message.width = 8
    message.height = 8
    message.step = 32
    message.pixel_format_type = ip.R_FLOAT32
    message.data = data
    message.header.stamp.sec = stamp_us // 1_000_000
    message.header.stamp.nsec = (stamp_us % 1_000_000) * 1000
    return message


def parse_ppm(raw: bytes) -> dict:
    marker = b"255\n"
    index = raw.index(marker)
    head = raw[:index].decode("ascii").split()
    fields = {}
    for token in head[2:4]:
        key, _, value = token.partition("=")
        fields[key] = value
    return {
        "frame_seq": int(fields.get("frame_seq", "-1")),
        "sim_time_us": int(fields.get("sim_time_us", "-1")),
        "width": int(head[4]),
        "height": int(head[5]),
        "pixels": raw[index + len(marker):],
    }


class Gateway:
    """One gateway process with its own partition, UDP port and runtime directory."""

    def __init__(self, binary: Path, root: Path, port: int, partition: str):
        self.binary = binary
        self.root = root
        self.partition = partition
        self.runtime = root / "runtime"
        self.runtime.mkdir(parents=True, exist_ok=True)
        self.stderr_path = root / "gateway.stderr.log"
        self._stderr = self.stderr_path.open("wb")
        self.timing_path = root / "image-timing.log"
        env = dict(os.environ)
        env["GZ_PARTITION"] = partition
        env["IGN_PARTITION"] = partition
        env["DRONE_RECORD_IMAGE_TIMING"] = "1"
        env["DRONE_IMAGE_TIMING_PATH"] = str(self.timing_path)
        argv = [str(binary),
                "--runtime-dir", str(self.runtime),
                "--vehicle-count", "1",
                "--udp-base-port", str(port),
                "--tof-topic", TOF_TOPIC,
                "--camera-topic", CAMERA_TOPIC,
                "--tof-noise-std-m", "0",
                "--tof-invalid-probability", "0",
                "--tof-mixed-pixel-probability", "0"]
        self.process = subprocess.Popen(argv, env=env, stdout=self._stderr,
                                        stderr=subprocess.STDOUT,
                                        start_new_session=True)

    def alive(self) -> bool:
        return self.process.poll() is None

    def stop(self, timeout: float = 5.0) -> dict:
        forced = False
        if self.process.poll() is None:
            os.killpg(os.getpgid(self.process.pid), signal.SIGTERM)
            try:
                self.process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                forced = True
                os.killpg(os.getpgid(self.process.pid), signal.SIGKILL)
                self.process.wait(timeout=timeout)
        self._stderr.close()
        lines = self.stderr_path.read_text(encoding="utf-8", errors="replace").splitlines()
        return {
            "returncode": self.process.returncode,
            "sigkill_after_timeout": forced,
            "stderr_lines": len(lines),
            "stderr_tail": lines[-20:],
        }


class Publisher:
    def __init__(self, node: Node, topic: str):
        self.publisher = node.advertise(topic, ip.Image)

    def ready(self, timeout: float, gateway: Gateway | None = None) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.publisher.has_connections():
                return True
            if gateway is not None and not gateway.alive():
                return False
            time.sleep(0.02)
        return False

    def send(self, message) -> None:
        self.publisher.publish(message)


def camera_publish(gateway: Gateway, publisher: Publisher, message,
                   timeout: float = 10.0) -> bool:
    if publisher.ready(timeout, gateway):
        publisher.send(message)
        return True
    return False


def wait_for(predicate, timeout: float, interval: float = 0.01):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            value = predicate()
        except (OSError, ValueError):
            value = None
        if value is not None:
            return value
        time.sleep(interval)
    return None


def read_json(path: Path):
    if not path.is_file():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def read_ppm(path: Path):
    if not path.is_file():
        return None
    return parse_ppm(path.read_bytes())


def read_json_at_stamp(path: Path, stamp_us: int):
    record = read_json(path)
    if record and record.get("sim_time_us") == stamp_us:
        return record
    return None


def read_ppm_at_stamp(path: Path, stamp_us: int):
    parsed = read_ppm(path)
    if parsed and parsed["sim_time_us"] == stamp_us:
        return parsed
    return None


def validate_tof(payload) -> str:
    """Return an empty string for a usable ToF observation, else the problem."""
    if not isinstance(payload, dict):
        return "not_object"
    if payload.get("kind") != "tof":
        return f"kind={payload.get('kind')!r}"
    if payload.get("vehicle") != 0 or payload.get("sensor") != 0:
        return f"vehicle_sensor={payload.get('vehicle')}/{payload.get('sensor')}"
    if not isinstance(payload.get("sim_time_us"), int) or payload["sim_time_us"] <= 0:
        return "sim_time_us"
    if len(payload.get("distance_m") or []) != 64:
        return "distance_cells"
    if len(payload.get("valid") or []) != 64:
        return "valid_cells"
    return ""


def run_receiver(sock: socket.socket, stop: threading.Event) -> None:
    while not stop.is_set():
        ready, _, _ = select.select([sock], [], [], 0.02)
        if not ready:
            continue
        while True:
            try:
                raw, _ = sock.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError as error:
                with lock:
                    decode_errors.append(f"recv:{error}")
                continue
            wall = time.monotonic()
            try:
                payload = json.loads(raw)
            except ValueError as error:
                with lock:
                    decode_errors.append(f"json:{error}")
                continue
            problem = validate_tof(payload)
            with lock:
                if problem:
                    decode_errors.append(problem)
                else:
                    tof_samples.append({"wall": wall,
                                        "sim_time_us": payload["sim_time_us"]})


def run_tof_publisher(publisher: Publisher, gateway: Gateway,
                      stop: threading.Event) -> None:
    stamp = 5_000_000
    if not publisher.ready(15.0, gateway):
        return
    while not stop.is_set():
        publisher.send(depth_message(stamp, 1.0))
        stamp += 20_000
        time.sleep(0.02)


def drain_fifo(fd: int, timeout: float) -> tuple[bytes, bool]:
    chunks: list[bytes] = []
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ready, _, _ = select.select([fd], [], [], 0.02)
        if not ready:
            continue
        try:
            chunk = os.read(fd, 1 << 20)
        except BlockingIOError:
            continue
        if not chunk:
            return b"".join(chunks), True
        chunks.append(chunk)
    return b"".join(chunks), False


STAGE_KEYS = ("t_entry", "t_copy", "t_submit", "t_deq", "t_conv0", "t_conv1",
              "t_ppm0", "t_ppm1", "t_json0", "t_json1")

NUMERIC_KEYS = {"hdr_sim_us", "callback_seq", "frame_seq", "tid", "tid_worker",
                "slot_replaced", "rc", *STAGE_KEYS}


def stage_order_ok(row: dict) -> bool:
    try:
        stages = [int(row[key]) for key in STAGE_KEYS]
    except (KeyError, TypeError, ValueError):
        return False
    if any(value <= 0 for value in stages):
        return False
    return all(earlier <= later for earlier, later in zip(stages, stages[1:]))


def parse_camera_rows(path: Path) -> list[dict]:
    rows: list[dict] = []
    if not path.is_file():
        return rows
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.startswith("cam "):
            continue
        row: dict = {}
        for token in line.split()[1:]:
            key, _, value = token.partition("=")
            if key in NUMERIC_KEYS:
                try:
                    row[key] = int(value)
                except ValueError:
                    row[key] = value
            else:
                row[key] = value
        rows.append(row)
    return rows


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--gateway",
                        default="/home/devcontainers/drone-sim/build-sensors/sensor_gateway")
    parser.add_argument("--root", required=True,
                        help="new output directory on a Linux filesystem; must not exist")
    parser.add_argument("--report", default="",
                        help="result path; defaults to ROOT/fixture-report.json")
    parser.add_argument("--udp-port", type=int, default=0)
    parser.add_argument("--timeout", type=float, default=120.0)
    args = parser.parse_args()

    binary = Path(args.gateway)
    if not binary.is_file():
        print(f"missing gateway binary: {binary}")
        return 2
    root = Path(args.root)
    if root.exists():
        print(f"refusing to reuse existing root: {root}")
        return 2
    report_path = Path(args.report) if args.report else root / "fixture-report.json"
    if report_path.exists():
        print(f"refusing to overwrite existing report: {report_path}")
        return 2
    root.mkdir(parents=True)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    (root / "fixture-root.json").write_text(json.dumps({
        "tool": "test_sensor_gateway_camera_pipeline",
        "created_by_pid": os.getpid(),
        "created_monotonic_us": monotonic_us(),
    }, ensure_ascii=False) + "\n", encoding="utf-8")

    partition = f"gw-camera-pipeline-{os.getpid()}"
    # The publishing nodes and the gateway process must share one partition.
    os.environ["GZ_PARTITION"] = partition
    os.environ["IGN_PARTITION"] = partition

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", args.udp_port))
    sock.setblocking(False)
    port = sock.getsockname()[1]

    gateway = Gateway(binary, root, port, partition)
    camera_node = Node()
    tof_node = Node()
    camera_pub = Publisher(camera_node, CAMERA_TOPIC.replace("{i}", "0"))
    tof_pub = Publisher(tof_node, TOF_TOPIC.replace("{i}", "0").replace("{s}", "0"))
    stop = threading.Event()
    receiver = threading.Thread(target=run_receiver, args=(sock, stop), daemon=True)
    tof_thread = threading.Thread(target=run_tof_publisher,
                                  args=(tof_pub, gateway, stop), daemon=True)
    receiver.start()
    tof_thread.start()

    watchdog_fired = threading.Event()

    def hard_stop() -> None:
        watchdog_fired.set()
        if gateway.alive():
            os.killpg(os.getpgid(gateway.process.pid), signal.SIGKILL)

    watchdog = threading.Timer(args.timeout, hard_stop)
    watchdog.start()

    runtime = gateway.runtime
    fifo = runtime / "camera_0.ppm.tmp"
    report: dict = {
        "root": str(root),
        "partition": partition,
        "udp_port": port,
        "gateway": {"path": str(binary), "sha256": sha256(binary)},
        "tof_window_s": TOF_WINDOW_S,
    }
    state = {"reader_fd": -1, "fifo_created": False}

    def scenario() -> None:
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            with lock:
                if tof_samples:
                    break
            if not gateway.alive():
                break
            time.sleep(0.02)
        with lock:
            tof_ok = bool(tof_samples)
        check("tof_subscription_confirmed", tof_ok)
        if not tof_ok:
            raise ArmAbort("tof_subscription")

        warm = None
        for _ in range(3):
            if not camera_publish(gateway, camera_pub,
                                  color_message(SMALL_SIDE, SMALL_SIDE, 0x40,
                                                WARM_STAMP_US)):
                break
            warm = wait_for(lambda: read_json_at_stamp(runtime / "camera_0.json",
                                                       WARM_STAMP_US), 4.0)
            if warm:
                break
        check("camera_subscription_confirmed", bool(warm))
        if not warm:
            raise ArmAbort("camera_subscription")
        warm_ppm = wait_for(lambda: read_ppm_at_stamp(runtime / "camera_0.ppm",
                                                      WARM_STAMP_US), 5.0)
        check("warmup_ppm_json_identity",
              bool(warm_ppm) and warm_ppm["frame_seq"] == warm.get("frame_seq"))

        try:
            os.mkfifo(fifo)
        except OSError as error:
            raise ArmAbort(f"mkfifo:{error.errno}") from error
        state["fifo_created"] = True
        try:
            state["reader_fd"] = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)
        except OSError as error:
            raise ArmAbort(f"fifo_open:{error.errno}") from error

        if not camera_publish(gateway, camera_pub,
                              color_message(BLOCK_WIDTH, BLOCK_HEIGHT, 0x08,
                                            BLOCK_STAMP_US)):
            raise ArmAbort("publish_block")
        write_started = wait_for(
            lambda: True if select.select([state["reader_fd"]], [], [], 0)[0] else None,
            20.0)
        check("blocked_write_started", write_started)
        if not write_started:
            raise ArmAbort("blocked_write")

        window_start_us = monotonic_us()
        # The first frame is blocked in the real write; the next two frames
        # replace each other in the latest slot.
        if not camera_publish(gateway, camera_pub,
                              color_message(SMALL_SIDE, SMALL_SIDE, 0x10,
                                            REPLACED_STAMP_US)):
            raise ArmAbort("publish_replaced")
        if not camera_publish(gateway, camera_pub,
                              color_message(SMALL_SIDE, SMALL_SIDE, FINAL_VALUE,
                                            FINAL_STAMP_US)):
            raise ArmAbort("publish_final")

        window_end_us = window_start_us + int(TOF_WINDOW_S * 1_000_000)
        while monotonic_us() < window_end_us:
            time.sleep(0.02)
        with lock:
            during = [item for item in tof_samples
                      if item["wall"] * 1_000_000 >= window_start_us]
            errors = list(decode_errors)
            samples_total = len(tof_samples)
        if during:
            gaps = [b["wall"] - a["wall"] for a, b in zip(during, during[1:])]
            max_gap_ms = round(max(gaps) * 1000.0, 1) if gaps else 0.0
            span_ms = round((during[-1]["wall"] - window_start_us / 1e6) * 1000.0, 1)
        else:
            max_gap_ms = None
            span_ms = 0.0
        report["tof"] = {
            "window_start_us": window_start_us,
            "window_end_us": window_end_us,
            "samples_total": samples_total,
            "samples_in_window": len(during),
            "decode_errors": errors[:10],
            "decode_error_count": len(errors),
            "max_gap_ms": max_gap_ms,
            "first_to_last_ms": span_ms,
        }
        check("tof_payloads_valid", not errors, len(errors))
        check("tof_received_while_camera_blocked", len(during) >= TOF_MIN_SAMPLES,
              f"samples={len(during)} max_gap_ms={max_gap_ms}")

        release_us = monotonic_us()
        captured, saw_eof = drain_fifo(state["reader_fd"], 20.0)
        os.close(state["reader_fd"])
        state["reader_fd"] = -1
        report["block"] = {
            "start_us": window_start_us,
            "release_us": release_us,
            "blocked_ms": round((release_us - window_start_us) / 1000.0, 1),
            "captured_bytes": len(captured),
            "saw_eof": saw_eof,
        }
        check("fifo_writer_finished", saw_eof)
        try:
            block_ppm = parse_ppm(captured)
        except (ValueError, IndexError):
            block_ppm = None
        check("blocked_frame_captured",
              bool(block_ppm) and block_ppm["sim_time_us"] == BLOCK_STAMP_US
              and block_ppm["pixels"] == solid_rgb(BLOCK_WIDTH, BLOCK_HEIGHT, 0x08),
              None if block_ppm is None else
              {"frame_seq": block_ppm["frame_seq"],
               "sim_time_us": block_ppm["sim_time_us"]})

        final_json = wait_for(lambda: read_json_at_stamp(runtime / "camera_0.json",
                                                         FINAL_STAMP_US), 20.0)
        final_ppm = wait_for(lambda: read_ppm_at_stamp(runtime / "camera_0.ppm",
                                                       FINAL_STAMP_US), 20.0)
        check("final_metadata_is_last_frame", bool(final_json),
              None if not final_json else final_json.get("frame_seq"))
        check("final_ppm_json_identity",
              bool(final_json) and bool(final_ppm)
              and final_ppm["frame_seq"] == final_json.get("frame_seq")
              and final_ppm["pixels"] == solid_rgb(SMALL_SIDE, SMALL_SIDE, FINAL_VALUE))
        if block_ppm and final_json:
            check("final_frame_seq_after_blocked",
                  final_json.get("frame_seq", 0) > block_ppm["frame_seq"],
                  {"block": block_ppm["frame_seq"],
                   "final": final_json.get("frame_seq")})
        report["final"] = {
            "json": final_json,
            "ppm": None if not final_ppm else {
                "frame_seq": final_ppm["frame_seq"],
                "sim_time_us": final_ppm["sim_time_us"],
            },
            "ppm_sha256": sha256(runtime / "camera_0.ppm")
            if (runtime / "camera_0.ppm").is_file() else None,
        }

        rows = parse_camera_rows(gateway.timing_path)
        report["timing_rows"] = rows
        block_rows = [row for row in rows if row.get("hdr_sim_us") == BLOCK_STAMP_US]
        final_rows = [row for row in rows if row.get("hdr_sim_us") == FINAL_STAMP_US]
        replaced_rows = [row for row in rows if row.get("hdr_sim_us") == REPLACED_STAMP_US]
        check("timing_block_row", len(block_rows) == 1, len(block_rows))
        check("timing_final_row", len(final_rows) == 1, len(final_rows))
        check("replaced_frame_has_no_row", not replaced_rows, len(replaced_rows))
        if block_rows and final_rows:
            block_row, final_row = block_rows[0], final_rows[0]
            check("slot_replaced_counts_overwrite",
                  int(final_row.get("slot_replaced", 0)) >= 1,
                  final_row.get("slot_replaced"))
            check("final_submit_before_release",
                  "t_submit" in final_row
                  and int(final_row["t_submit"]) < release_us,
                  {"t_submit": final_row.get("t_submit"), "release_us": release_us})
            check("final_dequeued_after_release",
                  "t_deq" in final_row and int(final_row["t_deq"]) > release_us,
                  {"t_deq": final_row.get("t_deq"), "release_us": release_us})
            check("callback_seq_gap_marks_replacement",
                  int(final_row.get("callback_seq", 0))
                  - int(block_row.get("callback_seq", 0)) >= 2,
                  {"block": block_row.get("callback_seq"),
                   "final": final_row.get("callback_seq")})
            check("callback_and_worker_threads_differ",
                  "tid_worker" in final_row
                  and int(final_row.get("tid_worker", 0)) > 0
                  and final_row.get("tid") != final_row.get("tid_worker"),
                  {"tid": final_row.get("tid"),
                   "tid_worker": final_row.get("tid_worker")})
            check("stage_order_monotonic", stage_order_ok(final_row),
                  {key: final_row.get(key) for key in STAGE_KEYS})
            check("blocked_ppm_write_spans_release",
                  int(block_row.get("t_ppm0", 0)) < release_us
                  < int(block_row.get("t_ppm1", 0)),
                  {"t_ppm0": block_row.get("t_ppm0"),
                   "t_ppm1": block_row.get("t_ppm1"),
                   "release_us": release_us})

    exit_info: dict = {}

    def stop_gateway_once() -> dict:
        if not exit_info:
            exit_info.update(gateway.stop())
        return exit_info

    try:
        scenario()
    except ArmAbort as abort:
        report["aborted"] = abort.reason
        check("arm_precondition", False, f"aborted at {abort.reason}")
    except Exception as error:
        report["error"] = repr(error)
        check("arm_exception", False, repr(error))
    finally:
        watchdog.cancel()
        stop.set()
        receiver.join(timeout=2.0)
        tof_thread.join(timeout=2.0)
        info = stop_gateway_once()
        report["gateway_exit"] = {key: info[key] for key in
                                  ("returncode", "sigkill_after_timeout")}
        if state["reader_fd"] >= 0:
            try:
                os.close(state["reader_fd"])
            except OSError as error:
                report["fifo_close_error"] = repr(error)
        if state["fifo_created"] and fifo.exists():
            try:
                fifo.unlink()
            except OSError as error:
                report["fifo_unlink_error"] = repr(error)
        sock.close()
        check("gateway_stopped_on_sigterm", not info["sigkill_after_timeout"])
        stderr_text = "\n".join(info["stderr_tail"])
        check("gateway_reported_no_frame_errors",
              "相机失败原因" not in stderr_text
              and "抛出异常" not in stderr_text,
              info["stderr_tail"])
        report["watchdog_fired"] = watchdog_fired.is_set()
        report["checks"] = checks
        report["ok"] = (bool(checks)
                        and all(entry["ok"] for entry in checks)
                        and "aborted" not in report
                        and "error" not in report
                        and not watchdog_fired.is_set())
        try:
            with report_path.open("x", encoding="utf-8") as handle:
                handle.write(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
        except FileExistsError:
            print(f"refusing to overwrite existing report: {report_path}")
            report["ok"] = False
        summary = {key: report[key] for key in
                   ("root", "ok", "tof", "block", "final",
                    "gateway_exit", "aborted", "error")
                   if key in report}
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if report.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
