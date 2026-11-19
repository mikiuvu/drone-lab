"""@file check_collector.py
@brief 在 WSL 中编译原生替身并注入采集器故障，检查退出、清理、JSONL 与 UART 接收契约。
@note 使用测试替身、管道和伪终端，不采集实板数据；生成 build/native 下的测试二进制。
"""
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.stdout.reconfigure(encoding="utf-8", errors="replace")
WSL = ["wsl", "-d", "Ubuntu-22.04", "--exec"]


def run(args, **kwargs):
    """@brief 在指定 WSL 中执行参数列表，捕获输出并限制到 60 s。
    @return 成功时的 stdout 字节；非零退出抛 RuntimeError。
    """
    result = subprocess.run(WSL + args, capture_output=True, timeout=60, **kwargs)
    if result.returncode:
        raise RuntimeError(f"{args}: {result.returncode}\n{result.stdout.decode('utf-8', 'replace')}\n{result.stderr.decode('utf-8', 'replace')}")
    return result.stdout


def linux_tests(root):
    # Executed by existing WSL Python, with argv preserving workspace spaces.
    """@brief 在 Linux 测试替身中验证参数、设备失败、管道背压及伪终端 MAVLink。
    @param root WSL 项目绝对路径，允许空格。
    @note 临时管道和 PTY 会创建并关闭，串口测试只检查替身未发送字节。
    """
    import fcntl
    import pty
    import select
    import termios
    import time

    binary = root + "/build/native/native-collector"
    sensor = ["--sensor", "/dev/i2c-0:0x29"]

    def case(mode, args=None, code=0, init=None, stop=None):
        """@brief 运行一个故障模式并核对退出码及可选初始化/停止次数。
        @return 完成的子进程结果；断言失败中止检查。
        """
        proc = subprocess.run([binary, mode] + (sensor if args is None else args), capture_output=True, timeout=8)
        assert proc.returncode == code, (mode, proc.returncode, proc.stderr)
        if init is not None:
            assert f"init={init} ".encode() in proc.stderr, proc.stderr
        if stop is not None:
            assert f"stop={stop} ".encode() in proc.stderr, proc.stderr
        return proc

    unit = case("units", args=[])
    maximum = json.loads(unit.stdout)
    assert len(maximum["distance_mm"]) == 64
    print(f"PASS maximal C storage JSON line: {len(unit.stdout)} bytes (<4096-byte Linux pipe atomic limit)")
    case("good", args=sensor + ["--sensor", "/dev/i2c-1:0x29"], init=2, stop=2)
    case("slow-init", args=sensor + ["--sensor", "/dev/i2c-1:0x29"], init=2, stop=2)
    case("init-fail", code=1, init=1, stop=0)
    case("init-stop", args=sensor + ["--sensor", "/dev/i2c-1:0x29"], code=1, init=1, stop=0)
    case("start-fail", code=1, stop=1)
    case("ready-fail", code=4, stop=1)
    bad_read = case("read-fail", code=4, stop=1)
    assert not bad_read.stdout
    timeout = case("no-data", code=4, stop=1)
    assert b"no new data for 5 seconds" in timeout.stderr and not timeout.stdout
    case("stop-fail", code=4, stop=1)
    for flag, value in [("--hz", "10junk"), ("--hz", "-1"), ("--hz", "4294967306"),
                        ("--baud", "115200x"), ("--baud", "9600"), ("--mavlink", ""),
                        ("--mavlink", "relative/path")]:
        case("good", args=sensor + [flag, value], code=2, init=0)
    case("good", args=sensor + sensor, code=2, init=0)
    case("good", args=["--sensor", "/dev/i2c-0:0x100000029"], code=2, init=0)
    case("good", args=sensor + ["--mavlink", "/dev/drone-test-no-such-tty"], code=5, init=0)
    fault_master, fault_slave = pty.openpty()
    try:
        case("read-error", args=sensor + ["--mavlink", os.ttyname(fault_slave)], code=5, stop=1)
    finally:
        os.close(fault_master);os.close(fault_slave)

    # An unread small pipe must fail instead of hanging or dropping a partial line.
    read_fd, write_fd = os.pipe()
    fcntl.fcntl(write_fd, fcntl.F_SETPIPE_SZ, 4096)
    proc = subprocess.Popen([binary, "output"] + sensor, stdout=write_fd, stderr=subprocess.PIPE)
    os.close(write_fd)
    _, error = proc.communicate(timeout=8)
    assert proc.returncode == 6, (proc.returncode, error)
    raw = os.read(read_fd, 65536)
    os.close(read_fd)
    assert raw and raw.endswith(b"\n")
    for line in raw.splitlines():
        json.loads(line)
    assert b"stop=1" in error

    # Broken output pipe also propagates failure, despite SIGPIPE handling.
    read_fd, write_fd = os.pipe()
    os.close(read_fd)
    proc = subprocess.Popen([binary, "output"] + sensor, stdout=write_fd, stderr=subprocess.PIPE)
    os.close(write_fd)
    _, error = proc.communicate(timeout=8)
    assert proc.returncode == 6 and b"stop=1" in error, error

    def receive_line(proc):
        """@brief 等待替身输出一条 JSON 记录，超时或进程退出视为检查失败。
        """
        assert select.select([proc.stdout], [], [], 3)[0], "UART JSON timed out"
        return json.loads(proc.stdout.readline())

    master, slave = pty.openpty()
    path = os.ttyname(slave)
    proc = subprocess.Popen([binary, "uart"] + sensor + ["--mavlink", path], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        for _ in range(100):
            if not termios.tcgetattr(slave)[3] & termios.ICANON:
                break
            time.sleep(0.01)
        else:
            raise AssertionError("UART was not configured raw")
        import math
        import struct

        def mavlink_v1(sequence, message_id, payload, crc_extra):
            packet = bytes([len(payload), sequence, 1, 1, message_id]) + payload
            crc = 0xffff
            for byte in packet + bytes([crc_extra]):
                tmp = byte ^ (crc & 0xff)
                tmp ^= (tmp << 4) & 0xff
                crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff
            return b"\xfe" + packet + struct.pack("<H", crc)

        def attitude(sequence, boot, roll=0.1):
            payload = struct.pack("<Iffffff", boot, roll, 0.2, 0.3, 0.0, 0.0, 0.0)
            return mavlink_v1(sequence, 30, payload, 39)

        frame = attitude(10, 120000)
        os.write(master, frame[:9])
        time.sleep(0.02)
        os.write(master, frame[9:])
        first = receive_line(proc)
        assert first["source_time_us"] == 120000000 and first["mavlink_sequence"] == 10
        assert first["uart_bytes_total"] == len(frame)
        assert abs(first["roll_deg"] - 5.72958) < 0.0001
        # Malformed CRC and nonfinite angles are consumed but never emitted.
        corrupted = bytearray(attitude(11, 120100)); corrupted[-1] ^= 0xff
        os.write(master, bytes(corrupted) + attitude(12, 120200, math.nan) + attitude(13, 100))
        reset = receive_line(proc)
        assert reset["source_time_us"] == 100000 and reset["mavlink_sequence"] == 13
        assert reset["nano_rx_monotonic_us"] >= first["nano_rx_monotonic_us"]
        assert reset["uart_bytes_total"] == 4 * len(frame)
        heartbeat = mavlink_v1(14, 0, struct.pack("<IBBBBB", 0, 2, 12, 128, 4, 3), 50)
        os.write(master, heartbeat)
        state = receive_line(proc)
        assert list(state) == [
            "schema", "type", "source", "vehicle", "system_id", "component_id",
            "armed", "autopilot", "nano_rx_monotonic_us", "mavlink_sequence", "uart_bytes_total",
        ]
        assert state["schema"] == 1 and state["type"] == "heartbeat" and state["source"] == "NANO"
        assert state["armed"] is True and state["autopilot"] == 12 and state["mavlink_sequence"] == 14
        assert state["uart_bytes_total"] == 4 * len(frame) + len(heartbeat)
        assert not select.select([master], [], [], 0)[0], "Collector wrote UART bytes"
        os.close(master); master = -1
        _, error = proc.communicate(timeout=8)
        assert proc.returncode == 5 and b"stop=1" in error, error
    finally:
        if proc.poll() is None:
            proc.kill(); proc.communicate()
        if master >= 0:
            os.close(master)
        os.close(slave)
    print("PASS collector: strict CLI, dual sensor, fault exit codes, init stop, frame timeout, cleanup, atomic full/broken pipe, PTY split/CRC/NaN/boot reset/heartbeat/hangup")


def main():
    """@brief 创建原生构建目录，用未定义行为检查器编译替身并运行 Linux 检查分支。
    """
    root = run(["wslpath", "-a", str(ROOT)]).decode("utf-8").strip()
    run(["mkdir", "-p", root + "/build/native"])
    includes = ["-I" + root + "/nano", "-I" + root + "/vendor/stm32-vl53l5cx/modules",
                "-isystem", root + "/vendor/mavlink"]
    for name, extra in [("collector", [root + "/nano/platform.c", "-lm"]), ("platform", [])]:
        run(["gcc", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                      "-fsanitize=undefined", "-fno-sanitize-recover=all"] + includes +
                     [root + f"/tests/native_{name}.c"] + extra + ["-o", root + f"/build/native/native-{name}"])
    print(run([root + "/build/native/native-platform"]).decode("utf-8").strip())
    print(run(["python3", root + "/scripts/check_collector.py", "--linux", root]).decode("utf-8").strip())


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--linux":
        linux_tests(sys.argv[2])
    else:
        main()
