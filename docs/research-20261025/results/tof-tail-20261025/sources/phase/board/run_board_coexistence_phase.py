"""板端定位与 NPU 前向同板并发可用性测试。

流程：先用同一套最终二进制与同一份预生成 ToF file 输入分别跑定位、NPU 单独基线，再让两者在同一
块板上重叠运行。定位进程先起，脚本轮询它的事件文件，读到主循环起点的 begin 事件后启动 NPU；
随后按两个报告里的 CLOCK_MONOTONIC 绝对纳秒判定 NPU 稳态窗口是否严格包含在定位主循环窗口内。
并发期间每 0.5 s 采样两进程与整机资源，结束依据是两份返回码文件，超时按总截止时间清理自身进程。

用法（单行，可直接复制）：
  python work/tof-tail-20261025/phase/board/run_board_coexistence_phase.py --localization-binary work/tof-tail-20261025/phase/board/build-riscv64/phase_replay_riscv --npu-runner build/npu-uint8-board-20261024/npu_forward_runner --map build/tof-bvh-sah-20261024/sah-map/terrain_rmuc2027.sah.rmtmap --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl --measurements work/tof-tail-20261025/phase/measurements/sync-s2027.jsonl --tof-phase-frac 0 --model build/npu-normalization-isolation-20261024/infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel --timing-frame build/npu-handoff/tpumlir/armor_frame_rgb.bin --seconds 9.99 --start 7 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 1 --iters 40 --warmup 5 --my-color 2 --image-width 640 --image-height 480 --input-write direct --output work/tof-tail-20261025/phase/board/runs/sync-A1

相位对照：同一份 phase 二进制配合 `--tof-phase-frac 0` 与 `--tof-phase-frac 0.3333333333333333`，
分别读入同步与错相量测文件；默认窗口为 `--seconds 9.99`（1000 tick、每路 150 帧共 450 帧）。
`--tof-phase-frac` 只作用于定位命令，NPU 前向不受影响。

上传后逐个核对远端与本地 SHA-256；结果、事件、stdout 与返回码文件逐字节取回并核对两侧哈希，
缺失或取回失败都记入 manifest，不静默吞掉。单个进程失败、主报告缺失、窗口不包含或 solo/并发
结果不一致时脚本以非零状态退出，并保留全部原始证据。
需要目标板可达、known_hosts 已记录其主机键，并可通过 NANO_SSH_PASSWORD（默认 root）登录。
输出目录必须为空：已有 manifest.json 或本次任一产物时直接拒绝，避免把上一轮结果当成本轮证据。
"""

import argparse
import json
import os
import posixpath
import shlex
import sys
import time
from pathlib import Path

import paramiko

# 本副本位于 work/ 下，仍然复用仓库 scripts 里的板端 SSH 辅助函数。
REPO_ROOT = Path(__file__).resolve().parents[4]
SCRIPTS_DIR = REPO_ROOT / "scripts"
if not (SCRIPTS_DIR / "run_board_localization.py").is_file():
    raise SystemExit("cannot locate repo scripts dir: " + str(SCRIPTS_DIR))
sys.path.insert(0, str(SCRIPTS_DIR))
from run_board_localization import (  # noqa: E402  (需要先加入 scripts 目录)
    DEFAULT_KNOWN_HOSTS,
    run,
    sha256,
    verify_remote_matches_local,
)

# NPU 稳态窗口与定位主循环窗口的相对时差容差：两个字段分别取自 CLOCK_MONOTONIC 与 steady_clock，
# 报告里 loop_wall_s/elapsed_s 只保留 4 位小数，因此不做浮点精确比较。
CLOCK_FIELD_TOLERANCE_S = 0.0001

# 四组运行的产物清单，共 18 个：全部 present 且两侧 SHA-256 相同才认为证据完整。
REQUIRED_ARTIFACTS = {
    "solo_localization": ("solo-loc.json", "solo-loc-events.jsonl", "solo-loc.stdout.txt",
                          "solo-loc.rc"),
    "solo_npu": ("solo-output.bin.json", "solo-output.bin", "solo-npu-events.jsonl",
                 "solo-npu.stdout.txt", "solo-npu.rc"),
    "concurrent_localization": ("co-loc.json", "co-loc-events.jsonl", "co-loc.stdout.txt",
                                "co-loc.rc"),
    "concurrent_npu": ("co-output.bin.json", "co-output.bin", "co-npu-events.jsonl",
                       "co-npu.stdout.txt", "co-npu.rc"),
}


def artifact_problems(artifacts):
    """列出不完整或未通过校验的产物；空列表表示 18 个产物齐备且两侧哈希一致。"""
    problems = []
    for group, names in REQUIRED_ARTIFACTS.items():
        for name in names:
            key = group + "/" + name
            entry = artifacts.get(key)
            if entry is None:
                problems.append(key + ": 未收集")
            elif not entry.get("present"):
                problems.append(key + ": 板端缺失")
            elif "error" in entry:
                problems.append(key + ": " + entry["error"])
            elif entry.get("local_sha256") != entry.get("remote_sha256"):
                problems.append(key + ": 两侧哈希不一致")
    return problems


def build_localization_command(binary, map_path, trajectory, measurements, output, events, args):
    parts = [
        binary,
        "--map", map_path,
        "--trajectory", trajectory,
        "--output", output,
        "--start", str(args.start),
        "--seconds", str(args.seconds),
        "--eval-start", str(args.eval_start),
        "--tof-hz", str(args.tof_hz),
        "--seed", str(args.seed),
        "--vehicles", str(args.vehicles),
        "--paced", str(args.paced),
        "--measurements", measurements,
        "--tof-phase-frac", str(args.tof_phase_frac),
    ]
    if events is not None:
        parts += ["--loop-events", events]
    return " ".join(shlex.quote(part) for part in parts)


def build_npu_command(runner, model, frame, output, events, args):
    parts = [
        runner,
        "--model", model,
        "--image-rgb", frame,
        "--image-width", str(args.image_width),
        "--image-height", str(args.image_height),
        "--my-color", str(args.my_color),
        "--input-write", args.input_write,
        "--iters", str(args.iters),
        "--warmup", str(args.warmup),
        "--dump-output", output,
        "--report", output + ".json",
    ]
    if events is not None:
        parts += ["--loop-events", events]
    return " ".join(shlex.quote(part) for part in parts)


def read_events(client, path):
    """读取事件文件；文件不存在或含无法解析的行时返回 None，避免把半截输出当成证据。"""
    out, _err, status = run(client, "cat " + shlex.quote(path) + " 2>/dev/null", timeout=60)
    if status != 0 or not out.strip():
        return None
    events = []
    for line in out.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            events.append(json.loads(line))
        except json.JSONDecodeError:
            return None
    return events


def event_ns(events):
    """取事件文件里 begin/end 两个纳秒值；缺失或不完整时返回 None。"""
    if not events:
        return None
    found = {}
    for event in events:
        if event.get("event") in ("begin", "end"):
            found[event["event"]] = event.get("ns")
    if "begin" not in found or "end" not in found:
        return None
    return found["begin"], found["end"]


def read_rc(client, path):
    """读取包装 shell 写出的返回码；文件尚未写出或内容不完整时返回 None。"""
    out, _err, _status = run(client, "cat " + shlex.quote(path) + " 2>/dev/null", timeout=30)
    text = out.strip()
    return int(text) if text.isdigit() else None


def wait_for_rc(client, path, deadline, poll=0.5):
    """等返回码文件出现。返回码由包装 shell 在被测进程结束后写出，是唯一的完成依据：
    kill -0 对 zombie 仍为真，不能用它判断结束。超时返回 None。"""
    while time.monotonic() < deadline:
        value = read_rc(client, path)
        if value is not None:
            return value
        time.sleep(poll)
    return None


def remote_exists(client, path):
    out, _err, _status = run(client, "test -f " + shlex.quote(path) + " && echo yes || echo no",
                             timeout=30)
    return out.strip().endswith("yes")


def launch_background(client, command, log_path, rc_path):
    """后台启动一个进程，返回包装 shell 与真实被测进程的 PID。

    内层 shell 用 POSIX 后台语义：`cmd &` 起被测进程、`$!` 是它的真实 PID 并写入 pidfile，
    随后 `wait "$child"` 拿到退出码写进 rc 文件。这样不依赖内核的
    /proc/<pid>/task/<pid>/children（本板没有），也不用 kill -0 判断结束（zombie 仍为真）。
    """
    pid_path = rc_path[:-3] + ".pid" if rc_path.endswith(".rc") else rc_path + ".pid"
    inner = (command + " & child=$!; echo $child > " + shlex.quote(pid_path)
             + "; wait \"$child\"; echo $? > " + shlex.quote(rc_path))
    wrapper = (
        "nohup sh -c " + shlex.quote(inner)
        + " > " + shlex.quote(log_path) + " 2>&1 < /dev/null & echo $!"
    )
    out, err, status = run(client, wrapper, timeout=60)
    if status != 0:
        raise RuntimeError("后台启动失败: " + err.strip())
    lines = [line for line in out.splitlines() if line.strip()]
    if not lines or not lines[-1].strip().isdigit():
        raise RuntimeError("无法解析后台 PID: " + repr(out))
    wrapper_pid = int(lines[-1].strip())
    pid = None
    for _attempt in range(50):
        pid = read_pidfile(client, pid_path)
        if pid is None:
            pid = scan_child_by_ppid(client, wrapper_pid)
        if pid is not None:
            break
        time.sleep(0.1)
    return {
        "wrapper_pid": wrapper_pid,
        "pid": pid,
        "pid_path": pid_path,
        "wrapper_identity": process_identity(client, wrapper_pid),
        "identity": process_identity(client, pid) if pid else None,
    }


def read_pidfile(client, path):
    """读取 pidfile 里的被测进程 PID；尚未写出或内容不完整时返回 None。"""
    out, _err, _status = run(client, "cat " + shlex.quote(path) + " 2>/dev/null", timeout=30)
    text = out.strip()
    return int(text) if text.isdigit() else None


def scan_child_by_ppid(client, parent_pid):
    """按 ps 的 PPID 列找子进程，作为 pidfile 不可用时的兜底。"""
    out, _err, status = run(client, "ps -eo pid,ppid 2>/dev/null", timeout=30)
    if status != 0:
        return None
    for line in out.splitlines():
        fields = line.split()
        if len(fields) == 2 and fields[0].isdigit() and fields[1].isdigit():
            if int(fields[1]) == parent_pid:
                return int(fields[0])
    return None


def parse_pid_stat(text):
    """解析 /proc/<pid>/stat 的 utime/stime/rss/starttime；字段名与 Linux 文档一致。"""
    close = text.rfind(")")
    if close < 0:
        return None
    fields = text[close + 2:].split()
    if len(fields) < 22:
        return None
    return {
        "state": fields[0],
        "utime_ticks": int(fields[11]),
        "stime_ticks": int(fields[12]),
        "starttime_ticks": int(fields[19]),
        "rss_pages": int(fields[21]),
    }


def process_identity(client, pid):
    """记录进程启动身份：PID、starttime 与命令行，用于确认测量窗口属于哪个进程。"""
    command = (
        "cat /proc/" + str(pid) + "/stat 2>/dev/null; echo '---'; "
        "tr '\\0' ' ' < /proc/" + str(pid) + "/cmdline 2>/dev/null"
    )
    out, _err, status = run(client, command, timeout=30)
    if status != 0 or "---" not in out:
        return {"pid": pid, "alive": False}
    stat_text, cmdline = out.split("---", 1)
    stat = parse_pid_stat(stat_text.strip())
    return {
        "pid": pid,
        "alive": stat is not None,
        "starttime_ticks": stat["starttime_ticks"] if stat else None,
        "cmdline": cmdline.strip(),
    }


def sample_command(pids):
    lines = [
        "echo \"procstat $(head -1 /proc/stat)\"",
        "echo \"memavailable $(awk '/MemAvailable/{print $2}' /proc/meminfo)\"",
        "echo \"uptime $(cut -d' ' -f1 /proc/uptime)\"",
        "echo \"thermal $(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null)\"",
    ]
    for pid in pids:
        lines.append(
            "if [ -r /proc/" + str(pid) + "/stat ]; then "
            "echo \"pid" + str(pid) + " $(cat /proc/" + str(pid) + "/stat)\"; "
            "else echo \"pid" + str(pid) + " GONE\"; fi"
        )
        # VmRSS 直接以 kB 给出，不依赖页大小；页大小在本板可能根本读不到。
        lines.append("echo \"pid" + str(pid) + "_rss $(awk '/^VmRSS/{print $2}' /proc/"
                     + str(pid) + "/status 2>/dev/null)\"")
    return "; ".join(lines)


def parse_cpu_line(text):
    fields = text.split()
    if not fields or fields[0] != "cpu":
        return None
    values = [int(value) for value in fields[1:11]]
    if len(values) < 5:
        return None
    total = sum(values)
    idle = values[3] + values[4]
    return {"total_ticks": total, "idle_ticks": idle, "busy_ticks": total - idle}


def take_sample(client, pids, local_clock):
    """一次采样：整机 procstat、MemAvailable、热区温度与两个进程的 stat。不可读字段记 null。"""
    out, _err, status = run(client, sample_command(pids), timeout=60)
    sample = {"local_monotonic_s": local_clock, "procstat": None, "memavailable_kib": None,
              "uptime_s": None, "thermal_millideg_c": None, "processes": {}, "rss_kib": {}}
    if status != 0:
        sample["error"] = "sample command failed"
        return sample
    for line in out.splitlines():
        key, _, rest = line.partition(" ")
        rest = rest.strip()
        if key == "procstat":
            sample["procstat"] = parse_cpu_line(rest)
        elif key == "memavailable":
            sample["memavailable_kib"] = int(rest) if rest.isdigit() else None
        elif key == "uptime":
            sample["uptime_s"] = float(rest) if rest else None
        elif key == "thermal":
            sample["thermal_millideg_c"] = int(rest) if rest.isdigit() else None
        elif key.startswith("pid") and key.endswith("_rss"):
            sample["rss_kib"][key[3:-4]] = int(rest) if rest.isdigit() else None
        elif key.startswith("pid"):
            pid = key[3:]
            if rest == "GONE":
                sample["processes"][pid] = None
            else:
                sample["processes"][pid] = parse_pid_stat(rest)
    return sample


def process_cpu_window(samples, pid, clock_ticks, page_size_bytes):
    """按采样序列给出该进程的窗口 CPU 秒数（首末样本差）与 RSS；数据不足时记 null。

    窗口跨度取板端 /proc/uptime 的首末差，分辨率就是采样间隔，只覆盖采样点之间的平均负载，
    不覆盖两次采样之间的峰值；主机 time.monotonic() 仅作独立交叉核对。时钟频率不可得时保留
    原始 tick 差，派生秒数记 null，不按默认值换算。RSS 优先用 /proc/<pid>/status 的 VmRSS，
    页大小不可得时不做乘法换算。
    """
    readings = [(item["uptime_s"], item["local_monotonic_s"], item["processes"].get(pid))
                for item in samples if item.get("processes", {}).get(pid)]
    if len(readings) < 2:
        return {"cpu_ticks_delta": None, "utime_ticks_delta": None, "stime_ticks_delta": None,
                "clock_ticks_per_s": clock_ticks, "window_s": None, "first_s": None,
                "last_s": None, "rss_kib_max": None, "rss_pages_max": None, "rss_source": None,
                "board_uptime_span_s": None, "host_monotonic_span_s": None}
    first_uptime, first_local, first = readings[0]
    last_uptime, last_local, last = readings[-1]
    utime_delta = last["utime_ticks"] - first["utime_ticks"]
    stime_delta = last["stime_ticks"] - first["stime_ticks"]
    ticks = utime_delta + stime_delta
    rss_pages = max(entry["rss_pages"] for _uptime, _local, entry in readings)
    direct_rss = [value for value in (item.get("rss_kib", {}).get(pid) for item in samples)
                  if value]
    rss_kib = max(direct_rss) if direct_rss else None
    rss_source = "/proc/<pid>/status VmRSS" if direct_rss else None
    if rss_kib is None and rss_pages and page_size_bytes:
        rss_kib = rss_pages * page_size_bytes // 1024
        rss_source = "rss_pages * page_size"
    uptime_span = None
    if first_uptime is not None and last_uptime is not None:
        uptime_span = last_uptime - first_uptime
    scale = 1.0 / clock_ticks if clock_ticks else None
    return {
        "cpu_ticks_delta": ticks,
        "utime_ticks_delta": utime_delta,
        "stime_ticks_delta": stime_delta,
        "clock_ticks_per_s": clock_ticks,
        "window_s": ticks * scale if scale else None,
        "first_s": (first["utime_ticks"] + first["stime_ticks"]) * scale if scale else None,
        "last_s": (last["utime_ticks"] + last["stime_ticks"]) * scale if scale else None,
        "board_uptime_span_s": uptime_span,
        "host_monotonic_span_s": last_local - first_local,
        "rss_kib_max": rss_kib,
        "rss_pages_max": rss_pages,
        "rss_source": rss_source,
    }


def sampling_intervals(samples):
    """相邻采样点的板端 uptime 间隔：睡眠请求不等于实际分辨率，资源窗口按实际间隔界定。"""
    uptimes = [item["uptime_s"] for item in samples if item.get("uptime_s") is not None]
    deltas = [later - earlier for earlier, later in zip(uptimes, uptimes[1:])]
    if not deltas:
        return {"count": 0, "min_s": None, "median_s": None, "max_s": None, "span_s": None}
    ordered = sorted(deltas)
    middle = len(ordered) // 2
    median = (ordered[middle] if len(ordered) % 2
              else 0.5 * (ordered[middle - 1] + ordered[middle]))
    return {"count": len(deltas), "min_s": ordered[0], "median_s": median, "max_s": ordered[-1],
            "span_s": uptimes[-1] - uptimes[0]}


def machine_cpu_window(samples, clock_ticks):
    """整机 CPU 覆盖全部采样点之间的窗口，与 NPU 稳态窗口是两个独立量，不做相加。

    busy_percent 是同一 USER_HZ 计数器的比值，与时钟频率无关；clock_ticks_per_s 只作说明。
    """
    readings = [(item["uptime_s"], item["procstat"]) for item in samples if item.get("procstat")]
    if len(readings) < 2:
        return {"busy_percent": None, "busy_ticks": None, "total_ticks": None,
                "board_uptime_span_s": None, "clock_ticks_per_s": clock_ticks}
    busy = readings[-1][1]["busy_ticks"] - readings[0][1]["busy_ticks"]
    total = readings[-1][1]["total_ticks"] - readings[0][1]["total_ticks"]
    uptime_span = None
    if readings[0][0] is not None and readings[-1][0] is not None:
        uptime_span = readings[-1][0] - readings[0][0]
    return {
        "busy_ticks": busy,
        "total_ticks": total,
        "busy_percent": (100.0 * busy / total) if total else None,
        "board_uptime_span_s": uptime_span,
        "clock_ticks_per_s": clock_ticks,
    }


def localization_view(payload):
    return {
        "measurement_kind": payload.get("measurement", {}).get("kind"),
        "tof_fingerprint_fnv1a64": payload.get("measurement", {}).get("tof_fingerprint_fnv1a64"),
        "input_fingerprint_fnv1a64": payload.get("measurement", {}).get("input_fingerprint_fnv1a64"),
        "xy_rmse_m": payload.get("xy_rmse_m"),
        "max_xy_error_m": payload.get("max_xy_error_m"),
        "xy_valid_fraction": payload.get("xy_valid_fraction"),
        "samples": payload.get("samples"),
        "tof_fused_accepted": payload.get("tof", {}).get("fused_accepted"),
        "tof_frames": payload.get("tof", {}).get("frames"),
        "loop": payload.get("loop"),
        "timing": payload.get("timing"),
        "memory": payload.get("memory"),
        "vehicles": payload.get("vehicles"),
    }


def npu_view(payload):
    end_to_end = payload.get("end_to_end", {})
    return {
        "model": payload.get("model"),
        "model_target": payload.get("model_target"),
        "input_tensor_fmt": payload.get("input_tensor_fmt"),
        "input_write": payload.get("input_write"),
        "iterations": payload.get("iterations"),
        "warmup": payload.get("warmup"),
        "detection_count": payload.get("detection_count"),
        "decode_ok": payload.get("decode_ok"),
        "decode_error": payload.get("decode_error"),
        "detections": payload.get("detections"),
        "forward_ms_mean": payload.get("stage_ms", {}).get("forward", {}).get("mean"),
        "end_to_end": end_to_end,
        "process_cpu": payload.get("process_cpu"),
        "machine_cpu": payload.get("machine_cpu"),
        "rss_kb": payload.get("rss_kb"),
    }


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.132.85.1")
    parser.add_argument("--known-hosts", type=Path, default=DEFAULT_KNOWN_HOSTS)
    parser.add_argument("--localization-binary", type=Path, required=True)
    parser.add_argument("--npu-runner", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--trajectory", type=Path, required=True)
    parser.add_argument("--measurements", type=Path, required=True,
                        help="H 的 file 模式 ToF 量测文件")
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--timing-frame", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--image-width", type=int, default=640)
    parser.add_argument("--image-height", type=int, default=480)
    parser.add_argument("--my-color", type=int, default=2)
    parser.add_argument("--input-write", default="direct",
                        help="固定 direct，与量化输入模型对齐")
    parser.add_argument("--iters", type=int, default=40)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--start", type=float, default=7.0)
    parser.add_argument("--seconds", type=float, default=9.99)
    parser.add_argument("--eval-start", type=float, default=3.0)
    parser.add_argument("--tof-hz", type=float, default=15.0)
    parser.add_argument("--seed", type=int, default=2027)
    parser.add_argument("--vehicles", type=int, default=1)
    parser.add_argument("--paced", default="1")
    parser.add_argument("--tof-phase-frac", type=float, default=0.0,
                        help="三路 ToF 采集相位：传感器 k 的曝光相对标称帧时刻错开 k*F*T。")
    parser.add_argument("--sample-interval", type=float, default=0.5)
    parser.add_argument("--ready-timeout", type=float, default=90.0)
    parser.add_argument("--co-timeout", type=float, default=240.0,
                        help="并发阶段总截止时间；超时即清理本次启动的进程并以非零状态退出")
    parser.add_argument("--password-env", default="NANO_SSH_PASSWORD")
    return parser.parse_args()


def main():
    args = parse_args()
    required = [args.localization_binary, args.npu_runner, args.map, args.trajectory,
                args.measurements, args.model, args.timing_frame, args.known_hosts]
    for path in required:
        if not path.is_file():
            raise FileNotFoundError("missing input: " + str(path))

    stamp = time.strftime("%Y%m%d-%H%M%S")
    remote = "/root/board-coexistence/" + stamp
    if (args.output / "manifest.json").exists():
        raise FileExistsError("输出目录已有 manifest.json，拒绝覆盖: "
                              + str(args.output / "manifest.json"))
    args.output.mkdir(parents=True, exist_ok=True)
    stale = sorted(name for names in REQUIRED_ARTIFACTS.values() for name in names
                   if (args.output / name).is_file())
    if stale:
        raise FileExistsError("输出目录已有本轮产物，拒绝覆盖: " + ", ".join(stale))

    uploads = {
        "board_localization_replay": args.localization_binary,
        "npu_forward_runner": args.npu_runner,
        "terrain.rmtmap": args.map,
        "truth.jsonl": args.trajectory,
        "measurements.jsonl": args.measurements,
        "model.cvimodel": args.model,
        "timing_frame.bin": args.timing_frame,
    }
    manifest = {
        "stamp": stamp,
        "host": args.host,
        "remote": remote,
        "inputs": {name: {"path": str(path), "bytes": path.stat().st_size, "sha256": sha256(path)}
                   for name, path in uploads.items()},
        "arguments": {
            "start": args.start, "seconds": args.seconds, "eval_start": args.eval_start,
            "tof_hz": args.tof_hz, "seed": args.seed, "vehicles": args.vehicles,
            "paced": args.paced, "iters": args.iters, "warmup": args.warmup,
            "tof_phase_frac": args.tof_phase_frac,
            "image_width": args.image_width, "image_height": args.image_height,
            "my_color": args.my_color, "input_write": args.input_write,
            "sample_interval_s": args.sample_interval,
        },
        "runs": {},
        "checks": {},
        "samples": [],
        "cleanup": [],
        "artifacts": {},
    }

    client = paramiko.SSHClient()
    client.load_host_keys(str(args.known_hosts))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    client.connect(args.host, username="root",
                   password=os.environ.get(args.password_env, "root"),
                   timeout=10, banner_timeout=15, auth_timeout=15,
                   look_for_keys=False, allow_agent=False)
    client.get_transport().set_keepalive(15)
    launched = []
    failure = None

    def collect(remote_name, local_name=None):
        """逐字节取回远端产物并核对两侧 SHA-256；缺失或取回失败都写进记录，不静默。"""
        local_name = local_name or remote_name
        entry = {"remote": remote_name, "local": local_name}
        remote_path = posixpath.join(remote, remote_name)
        if not remote_exists(client, remote_path):
            entry["present"] = False
            return entry
        entry["present"] = True
        try:
            local_path = args.output / local_name
            with client.open_sftp() as sftp:
                sftp.get(remote_path, str(local_path))
            entry.update(verify_remote_matches_local(client, remote_path, local_path))
        except Exception as exc:
            entry["error"] = "{}: {}".format(type(exc).__name__, exc)
        return entry

    def collect_required():
        """补齐清单里缺失或校验失败的产物；已 present 且无错误的条目不重复下载。"""
        for group, names in REQUIRED_ARTIFACTS.items():
            for name in names:
                key = group + "/" + name
                entry = manifest["artifacts"].get(key)
                if entry is not None and entry.get("present") and "error" not in entry:
                    continue
                manifest["artifacts"][key] = collect(name)

    def read_local_json(name):
        return json.loads((args.output / name).read_text(encoding="utf-8"))

    def run_solo(label, prefix, command, timeout):
        """后台起、按返回码文件判定结束；stdout/rc 落盘供逐字节取回。"""
        rc_path = posixpath.join(remote, prefix + ".rc")
        launch = launch_background(
            client, command, posixpath.join(remote, prefix + ".stdout.txt"), rc_path)
        launched.append(launch)
        record = {
            "command": command,
            "wrapper_pid": launch["wrapper_pid"],
            "pid": launch["pid"],
            "identity": launch["identity"],
            "wrapper_identity": launch["wrapper_identity"],
        }
        manifest["runs"][label] = record
        exit_status = wait_for_rc(client, rc_path, time.monotonic() + timeout)
        record["exit_status"] = exit_status
        print(label, "exit", exit_status, flush=True)
        if exit_status is None:
            raise RuntimeError(label + " 未在超时内写出返回码")
        if exit_status != 0:
            raise RuntimeError(label + " exited " + str(exit_status))
        return record

    try:
        probe = (
            "mkdir -p " + shlex.quote(remote) + "; echo \"arch=$(uname -m)\"; "
            "echo \"boot_id=$(cat /proc/sys/kernel/random/boot_id 2>/dev/null)\"; "
            "echo \"clk_tck=$(getconf CLK_TCK 2>/dev/null)\"; "
            "echo \"page_size_getconf=$(getconf PAGESIZE 2>/dev/null)\"; "
            "echo \"page_size_smaps=$(awk '/^KernelPageSize/{print $2 * 1024; exit}' "
            "/proc/self/smaps 2>/dev/null)\"; "
            "head -3 /proc/meminfo"
        )
        out, err, status = run(client, probe, timeout=60)
        if status != 0:
            raise RuntimeError("remote setup failed: " + err.strip())
        probed = {}
        meminfo = []
        for line in out.splitlines():
            key, separator, value = line.partition("=")
            if separator and key in ("arch", "boot_id", "clk_tck", "page_size_getconf",
                                     "page_size_smaps"):
                probed[key] = value.strip()
            elif line.strip():
                meminfo.append(line.strip())
        manifest["arch"] = probed.get("arch")
        manifest["boot_id"] = probed.get("boot_id") or None
        clk_tck = probed.get("clk_tck", "")
        manifest["clock_ticks_per_s"] = int(clk_tck) if clk_tck.isdigit() else None
        page_size = None
        page_size_source = None
        for key, source in (("page_size_getconf", "getconf PAGESIZE"),
                            ("page_size_smaps", "/proc/self/smaps KernelPageSize")):
            value = probed.get(key, "")
            if page_size is None and value.isdigit():
                page_size = int(value)
                page_size_source = source
        manifest["page_size_bytes"] = page_size
        manifest["page_size_source"] = page_size_source
        manifest["device_before"] = out.strip()
        # getconf 缺失时保留原始 tick 计数，不猜时钟频率；派生秒数一律记 null。
        clock_ticks = manifest["clock_ticks_per_s"]
        manifest["clock_ticks_source"] = ("getconf CLK_TCK" if clock_ticks
                                          else "unavailable: raw ticks kept")

        with client.open_sftp() as sftp:
            for name, path in uploads.items():
                sftp.put(str(path), posixpath.join(remote, name))
                print("uploaded", name, path.stat().st_size, flush=True)
        remote_inputs = {}
        for name, path in uploads.items():
            remote_inputs[name] = verify_remote_matches_local(
                client, posixpath.join(remote, name), path)
        manifest["remote_inputs"] = remote_inputs

        out, err, status = run(client, "chmod +x " + shlex.quote(posixpath.join(remote, "board_localization_replay"))
                               + " " + shlex.quote(posixpath.join(remote, "npu_forward_runner")), timeout=60)
        if status != 0:
            raise RuntimeError("chmod failed: " + err.strip())

        # --- 单独基线：定位（预生成 ToF file 输入，paced） ---
        run_solo("solo_localization", "solo-loc",
                 build_localization_command(posixpath.join(remote, "board_localization_replay"),
                                            posixpath.join(remote, "terrain.rmtmap"),
                                            posixpath.join(remote, "truth.jsonl"),
                                            posixpath.join(remote, "measurements.jsonl"),
                                            posixpath.join(remote, "solo-loc.json"),
                                            posixpath.join(remote, "solo-loc-events.jsonl"), args),
                 timeout=max(300, int(args.seconds) * 60 + 300))
        collect_required()
        solo_loc = read_local_json("solo-loc.json")
        manifest["runs"]["solo_localization"]["events"] = read_events(
            client, posixpath.join(remote, "solo-loc-events.jsonl"))
        manifest["runs"]["solo_localization"]["view"] = localization_view(solo_loc)

        # --- 单独基线：NPU（40 iters / 5 warmup，稳态约 6 s） ---
        run_solo("solo_npu", "solo-npu",
                 build_npu_command(posixpath.join(remote, "npu_forward_runner"),
                                   posixpath.join(remote, "model.cvimodel"),
                                   posixpath.join(remote, "timing_frame.bin"),
                                   posixpath.join(remote, "solo-output.bin"),
                                   posixpath.join(remote, "solo-npu-events.jsonl"), args),
                 timeout=600)
        collect_required()
        solo_npu = read_local_json("solo-output.bin.json")
        manifest["runs"]["solo_npu"]["events"] = read_events(
            client, posixpath.join(remote, "solo-npu-events.jsonl"))
        manifest["runs"]["solo_npu"]["view"] = npu_view(solo_npu)

        # --- 并发：定位先起，读到 begin 事件后再启动 NPU ---
        co_loc_events = posixpath.join(remote, "co-loc-events.jsonl")
        co_npu_events = posixpath.join(remote, "co-npu-events.jsonl")
        co_loc_rc_path = posixpath.join(remote, "co-loc.rc")
        co_npu_rc_path = posixpath.join(remote, "co-npu.rc")
        loc_launch = launch_background(
            client,
            build_localization_command(posixpath.join(remote, "board_localization_replay"),
                                       posixpath.join(remote, "terrain.rmtmap"),
                                       posixpath.join(remote, "truth.jsonl"),
                                       posixpath.join(remote, "measurements.jsonl"),
                                       posixpath.join(remote, "co-loc.json"), co_loc_events, args),
            posixpath.join(remote, "co-loc.stdout.txt"), posixpath.join(remote, "co-loc.rc"))
        launched.append(loc_launch)
        loc_pid = loc_launch["pid"]
        if loc_pid is None:
            raise RuntimeError("未能解析定位进程 PID")
        manifest["runs"]["concurrent_localization"] = {
            "wrapper_pid": loc_launch["wrapper_pid"],
            "pid": loc_pid,
            "identity": loc_launch["identity"],
            "wrapper_identity": loc_launch["wrapper_identity"],
        }

        ready = None
        deadline = time.monotonic() + args.ready_timeout
        while time.monotonic() < deadline:
            events = read_events(client, co_loc_events)
            if events and any(event.get("event") == "begin" for event in events):
                ready = events
                break
            if read_rc(client, co_loc_rc_path) is not None:
                raise RuntimeError("定位进程在写出 begin 事件前结束")
            time.sleep(0.2)
        if ready is None:
            raise RuntimeError("等待定位 begin 事件超时")
        manifest["runs"]["concurrent_localization"]["ready_events"] = ready

        npu_launch = launch_background(
            client,
            build_npu_command(posixpath.join(remote, "npu_forward_runner"),
                              posixpath.join(remote, "model.cvimodel"),
                              posixpath.join(remote, "timing_frame.bin"),
                              posixpath.join(remote, "co-output.bin"), co_npu_events, args),
            posixpath.join(remote, "co-npu.stdout.txt"), posixpath.join(remote, "co-npu.rc"))
        launched.append(npu_launch)
        npu_pid = npu_launch["pid"]
        if npu_pid is None:
            raise RuntimeError("未能解析 NPU 进程 PID")
        manifest["runs"]["concurrent_npu"] = {
            "wrapper_pid": npu_launch["wrapper_pid"],
            "pid": npu_pid,
            "identity": npu_launch["identity"],
            "wrapper_identity": npu_launch["wrapper_identity"],
        }

        pids = [str(loc_pid), str(npu_pid)]
        # 结束依据是两份返回码文件；kill -0 对 zombie 仍为真，不能作为完成判据。
        co_deadline = time.monotonic() + args.co_timeout
        while True:
            manifest["samples"].append(take_sample(client, pids, time.monotonic()))
            loc_rc = read_rc(client, co_loc_rc_path)
            npu_rc = read_rc(client, co_npu_rc_path)
            if loc_rc is not None and npu_rc is not None:
                break
            if time.monotonic() > co_deadline:
                raise RuntimeError(
                    "并发运行超过 --co-timeout {:.0f}s：已采样 {} 次，返回码 loc={} npu={}".format(
                        args.co_timeout, len(manifest["samples"]), loc_rc, npu_rc))
            time.sleep(args.sample_interval)

        manifest["runs"]["concurrent_localization"]["exit_status"] = loc_rc
        manifest["runs"]["concurrent_npu"]["exit_status"] = npu_rc
        collect_required()
        manifest["runs"]["concurrent_localization"]["events"] = read_events(client, co_loc_events)
        manifest["runs"]["concurrent_npu"]["events"] = read_events(client, co_npu_events)
        if loc_rc != 0 or npu_rc != 0:
            raise RuntimeError("并发进程退出码非零: localization={} npu={}".format(loc_rc, npu_rc))

        co_loc = read_local_json("co-loc.json")
        co_npu = read_local_json("co-output.bin.json")
        manifest["runs"]["concurrent_localization"]["view"] = localization_view(co_loc)
        manifest["runs"]["concurrent_npu"]["view"] = npu_view(co_npu)

        # --- 判定 ---
        loc_loop = co_loc["loop"]
        npu_end = co_npu["end_to_end"]
        checks = manifest["checks"]
        checks["clockid_match"] = (loc_loop.get("clockid") == "CLOCK_MONOTONIC"
                                  and npu_end.get("clockid") == "CLOCK_MONOTONIC")
        checks["localization_window_closes"] = (
            abs((loc_loop["end_ns"] - loc_loop["begin_ns"]) * 1e-9 - loc_loop["elapsed_s"])
            <= CLOCK_FIELD_TOLERANCE_S
            and abs(loc_loop["elapsed_s"] - loc_loop["wall_s"]) <= CLOCK_FIELD_TOLERANCE_S)
        checks["npu_clock_fields_close"] = (
            abs((npu_end["end_ns"] - npu_end["begin_ns"]) * 1e-9 - npu_end["elapsed_s"])
            <= CLOCK_FIELD_TOLERANCE_S
            and abs(npu_end["elapsed_s"] - npu_end["loop_wall_s"]) <= CLOCK_FIELD_TOLERANCE_S)
        checks["npu_window_strictly_inside_localization"] = (
            loc_loop["begin_ns"] < npu_end["begin_ns"] and npu_end["end_ns"] < loc_loop["end_ns"])
        checks["events_match_report_fields"] = (
            event_ns(manifest["runs"]["concurrent_localization"].get("events"))
            == (loc_loop["begin_ns"], loc_loop["end_ns"])
            and event_ns(manifest["runs"]["concurrent_npu"].get("events"))
            == (npu_end["begin_ns"], npu_end["end_ns"]))

        solo_view = manifest["runs"]["solo_localization"]["view"]
        co_view = manifest["runs"]["concurrent_localization"]["view"]
        checks["localization_matches_solo"] = all(
            solo_view[key] == co_view[key]
            for key in ("tof_fingerprint_fnv1a64", "input_fingerprint_fnv1a64", "xy_rmse_m",
                        "max_xy_error_m", "xy_valid_fraction", "samples", "tof_fused_accepted",
                        "tof_frames"))
        solo_npu_view = manifest["runs"]["solo_npu"]["view"]
        co_npu_view = manifest["runs"]["concurrent_npu"]["view"]
        checks["npu_detections_match_solo"] = (
            solo_npu_view["detections"] == co_npu_view["detections"]
            and solo_npu_view["detection_count"] == co_npu_view["detection_count"]
            and solo_npu_view["decode_ok"] == co_npu_view["decode_ok"])
        checks["npu_output_bin_matches_solo"] = (
            manifest["artifacts"]["solo_npu/solo-output.bin"]["local_sha256"]
            == manifest["artifacts"]["concurrent_npu/co-output.bin"]["local_sha256"])
        checks["npu_model_and_write_mode_fixed"] = (
            solo_npu_view["input_tensor_fmt"] == co_npu_view["input_tensor_fmt"]
            and solo_npu_view["input_write"] == "direct" == co_npu_view["input_write"]
            and solo_npu_view["iterations"] == args.iters
            and solo_npu_view["warmup"] == args.warmup)
        manifest["artifact_problems"] = artifact_problems(manifest["artifacts"])
        checks["artifacts_complete"] = not manifest["artifact_problems"]

        manifest["sampling"] = {
            "sleep_interval_s": args.sample_interval,
            "resolution_note": "资源窗口由板端 /proc/uptime 的相邻采样点界定，实际间隔见 "
                               "derived.sampling_interval_s：每次采样包含多次远端往返，明显大于"
                               "睡眠请求；只反映采样点之间的平均负载，不覆盖间隔内的峰值。",
            "cpu_separation_note": "进程 CPU 与整机 CPU 分开统计，不相加；整机 CPU 覆盖全部采样点"
                                   "窗口，NPU 稳态窗口取自其报告字段。",
            "clock_note": "CLK_TCK 与页大小按板端实际读数记录；取不到时保留原始 tick 差、派生"
                          "秒数与 RSS 记 null，不按默认值换算；两个工具报告自身的 rusage 仍可用。",
        }
        manifest["derived"] = {
            "localization_loop_window_s": loc_loop["elapsed_s"],
            "npu_steady_window_s": npu_end["elapsed_s"],
            "npu_steady_hz": npu_end.get("hz"),
            "sample_count": len(manifest["samples"]),
            "sampling_interval_s": sampling_intervals(manifest["samples"]),
            "concurrent_localization_process_cpu": process_cpu_window(
                manifest["samples"], str(loc_pid), clock_ticks, manifest["page_size_bytes"]),
            "concurrent_npu_process_cpu": process_cpu_window(
                manifest["samples"], str(npu_pid), clock_ticks, manifest["page_size_bytes"]),
            "concurrent_machine_cpu": machine_cpu_window(manifest["samples"], clock_ticks),
        }

        checks["valid"] = all(value for key, value in checks.items() if key != "valid")
        if not checks["valid"]:
            failure = RuntimeError("并发窗口判定未通过: "
                                   + json.dumps(checks, ensure_ascii=False))

        out, _err, _status = run(client, "free -k | head -2; cat /sys/class/thermal/thermal_zone0/temp"
                                 " 2>/dev/null; cat /proc/loadavg", timeout=60)
        manifest["device_after"] = out.strip()
    except Exception as exc:  # 保留证据后以非零状态退出
        failure = exc
        manifest["error"] = "{}: {}".format(type(exc).__name__, exc)
    finally:
        def still_ours(pid, identity):
            """只有 starttime 与启动记录一致时才认为是本次启动的进程，避免 PID 复用误杀。"""
            if pid is None:
                return False
            current = process_identity(client, pid)
            if not current.get("alive"):
                return False
            recorded = (identity or {}).get("starttime_ticks")
            if recorded is None:
                return True
            return current.get("starttime_ticks") == recorded

        for entry in launched:
            for key in ("pid", "wrapper_pid"):
                pid = entry[key]
                identity = entry.get(key.replace("pid", "identity"))
                if pid is None:
                    continue
                try:
                    if still_ours(pid, identity):
                        _kill_out, _kill_err, kill_status = run(client, "kill " + str(pid), timeout=30)
                        manifest["cleanup"].append({"pid": pid, "kill_status": kill_status})
                except Exception as cleanup_error:
                    manifest["cleanup"].append({"pid": pid, "error": str(cleanup_error)})
        try:
            manifest["cleanup_verified"] = not any(
                still_ours(entry[key], entry.get(key.replace("pid", "identity")))
                for entry in launched for key in ("pid", "wrapper_pid"))
        except Exception as cleanup_error:
            manifest["cleanup_verified"] = None
            manifest["cleanup"].append({"error": "cleanup verification failed: "
                                                 + str(cleanup_error)})
        # 失败路径也把清单里已存在的产物逐字节取回；缺失与错误写进记录，不静默。
        try:
            collect_required()
            manifest["artifact_problems"] = artifact_problems(manifest["artifacts"])
        except Exception as collect_error:
            manifest["artifacts_error"] = "{}: {}".format(type(collect_error).__name__,
                                                          collect_error)
        client.close()

    (args.output / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    print("manifest:", args.output / "manifest.json")
    if failure is not None:
        raise failure
    print("checks:", json.dumps(manifest["checks"], ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
