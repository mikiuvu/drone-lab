"""@file operator_control.py
@brief 构建、校验并向仿真伴随进程（1–4 架及以上机群）发送人工控制指令。
@note 伴随端监听 WSL 回环 UDP 20000 + vehicle；Windows 界面通过 WSL 执行本脚本将指令送达回环端口。
"""

import argparse
import json
import math
import os
import socket
import time
from pathlib import Path

OPERATOR_PORT_BASE = 20000
VALID_ACTIONS = (
    "arm_takeoff",
    "goto",
    "velocity",
    "hold",
    "return_home",
    "land",
    "resume_mission",
)

ACTION_LABELS = {
    "arm_takeoff": "解锁起飞",
    "goto": "指点飞行",
    "velocity": "速度控制",
    "hold": "原地悬停",
    "return_home": "返航起点",
    "land": "自动降落",
    "resume_mission": "恢复任务",
}


def next_sequence(now_ns=None):
    """生成严格递增的无符号微秒级指令序号。"""
    stamp = time.time_ns() if now_ns is None else int(now_ns)
    return max(1, stamp // 1_000)


def _finite_float(value, name, low=None, high=None):
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f"{name} 必须为有限数值")
    if low is not None and val < low:
        raise ValueError(f"{name} 不能小于 {low}")
    if high is not None and val > high:
        raise ValueError(f"{name} 不能大于 {high}")
    return val


def _formation_offsets(vehicles, spawns=None, spacing_m=0.65):
    """计算多机同时指点时的水平编队偏移（单机偏移为零，多机优先保留出生点相对队形）。"""
    if len(vehicles) <= 1:
        return {vid: (0.0, 0.0) for vid in vehicles}
    spawn_xy = {}
    for item in spawns or ():
        try:
            vid = item["id"]
            if type(vid) is int and vid in vehicles:
                sx, sy = float(item["x"]), float(item["y"])
                if math.isfinite(sx) and math.isfinite(sy):
                    spawn_xy[vid] = (sx, sy)
        except (KeyError, TypeError, ValueError):
            continue
    if len(spawn_xy) == len(vehicles):
        cx = sum(p[0] for p in spawn_xy.values()) / len(vehicles)
        cy = sum(p[1] for p in spawn_xy.values()) / len(vehicles)
        offsets = {vid: (spawn_xy[vid][0] - cx, spawn_xy[vid][1] - cy) for vid in vehicles}
        min_pair = min(
            math.dist(offsets[a], offsets[b])
            for idx, a in enumerate(vehicles)
            for b in vehicles[idx + 1 :]
        )
        if min_pair >= 0.25:
            return offsets
    cols = 2 if len(vehicles) <= 4 else math.ceil(math.sqrt(len(vehicles)))
    rows = math.ceil(len(vehicles) / cols)
    offsets = {}
    for idx, vid in enumerate(vehicles):
        r, c = divmod(idx, cols)
        ox = ((rows - 1) / 2.0 - r) * spacing_m
        oy = (c - (cols - 1) / 2.0) * spacing_m
        offsets[vid] = (ox, oy)
    return offsets


def build_operator_commands(
    action,
    vehicles,
    *,
    sequence=None,
    spawns=None,
    formation=True,
    **params,
):
    """为选中的 1..N 架无人机生成 schema=1 operator_command 字典列表。"""
    if action not in VALID_ACTIONS:
        raise ValueError(f"不支持的控制指令类型：{action}")
    if not vehicles:
        raise ValueError("请至少选择 1 架无人机")
    clean_ids = []
    seen = set()
    for vid in vehicles:
        if type(vid) is not int or not 0 <= vid <= 245:
            raise ValueError(f"无人机编号超出范围：{vid}")
        if vid not in seen:
            seen.add(vid)
            clean_ids.append(vid)

    base_seq = next_sequence() if sequence is None else int(sequence)
    if base_seq <= 0:
        raise ValueError("sequence 必须为正整数")

    offsets = (
        _formation_offsets(clean_ids, spawns=spawns)
        if (action == "goto" and formation and len(clean_ids) > 1)
        else {vid: (0.0, 0.0) for vid in clean_ids}
    )

    commands = []
    for idx, vid in enumerate(clean_ids):
        cmd = {
            "schema": 1,
            "kind": "operator_command",
            "vehicle": vid,
            "sequence": base_seq + idx,
            "action": action,
        }
        if action == "arm_takeoff":
            cmd["z_m"] = _finite_float(params.get("z_m", 1.2), "目标高度 Z", 0.3, 3.5)
            if params.get("yaw_rad") is not None:
                cmd["yaw_rad"] = _finite_float(params["yaw_rad"], "目标航向")
            if params.get("max_speed_mps") is not None:
                cmd["max_speed_mps"] = _finite_float(params["max_speed_mps"], "最大速度", 0.1, 2.5)
        elif action == "goto":
            x_m = _finite_float(params["x_m"], "目标 X", -50.0, 50.0)
            y_m = _finite_float(params["y_m"], "目标 Y", -50.0, 50.0)
            z_m = _finite_float(params.get("z_m", 1.2), "目标高度 Z", 0.2, 3.5)
            ox, oy = offsets[vid]
            cmd["x_m"] = round(x_m + ox, 4)
            cmd["y_m"] = round(y_m + oy, 4)
            cmd["z_m"] = round(z_m, 4)
            if params.get("yaw_rad") is not None:
                cmd["yaw_rad"] = _finite_float(params["yaw_rad"], "目标航向")
            cmd["max_speed_mps"] = _finite_float(params.get("max_speed_mps", 0.8), "最大速度", 0.1, 2.5)
            cmd["arm"] = bool(params.get("arm", True))
        elif action == "velocity":
            cmd["vx_flu_mps"] = _finite_float(params.get("vx_flu_mps", 0.0), "前向速度 Vx", -2.0, 2.0)
            cmd["vy_flu_mps"] = _finite_float(params.get("vy_flu_mps", 0.0), "左向速度 Vy", -2.0, 2.0)
            cmd["vz_flu_mps"] = _finite_float(params.get("vz_flu_mps", 0.0), "升降速度 Vz", -1.0, 1.0)
            cmd["yaw_rate_rad_s"] = _finite_float(params.get("yaw_rate_rad_s", 0.0), "偏航角速度", -1.8, 1.8)
            cmd["duration_s"] = _finite_float(params.get("duration_s", 2.0), "持续时间", 0.1, 30.0)
            cmd["arm"] = bool(params.get("arm", False))
        elif action == "return_home":
            cmd["z_m"] = _finite_float(params.get("z_m", 1.2), "返航高度 Z", 0.3, 3.5)
            cmd["max_speed_mps"] = _finite_float(params.get("max_speed_mps", 0.8), "最大速度", 0.1, 2.5)
            cmd["arm"] = bool(params.get("arm", True))
        commands.append(cmd)
    return commands


def send_commands_udp(commands, host="127.0.0.1", port_base=OPERATOR_PORT_BASE, run_dir=None):
    """通过回环 UDP 将每条控制指令发往对应伴随进程端口，并可选追加审计日志。"""
    sent = 0
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for cmd in commands:
            vid = int(cmd["vehicle"])
            port = int(port_base) + vid
            payload = json.dumps(cmd, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
            sock.sendto(payload, (host, port))
            sent += 1
    if run_dir:
        folder = Path(run_dir)
        if folder.is_dir():
            log_path = folder / "operator_commands.jsonl"
            stamp_s = time.time()
            with log_path.open("a", encoding="utf-8") as handle:
                for cmd in commands:
                    record = dict(cmd, host_wall_s=stamp_s)
                    handle.write(json.dumps(record, ensure_ascii=False) + "\n")
    return sent


def to_wsl_path(path):
    """将 Windows 盘符路径映射为 WSL /mnt/<drive>/ 路径。"""
    raw = str(Path(path).resolve())
    if os.name == "nt" and len(raw) >= 3 and raw[1] == ":":
        return "/mnt/" + raw[0].lower() + raw[2:].replace("\\", "/")
    return raw


def main(argv=None):
    parser = argparse.ArgumentParser(description="向仿真伴随进程发送人工控制指令")
    parser.add_argument("--payload", required=True, help="JSON 数组格式的控制指令列表")
    parser.add_argument("--port-base", type=int, default=OPERATOR_PORT_BASE)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--run-dir", help="当前仿真运行目录（可选，用于写入审计日志）")
    args = parser.parse_args(argv)
    commands = json.loads(args.payload)
    if not isinstance(commands, list) or not commands:
        raise SystemExit("payload must be a non-empty JSON array")
    sent = send_commands_udp(
        commands,
        host=args.host,
        port_base=args.port_base,
        run_dir=args.run_dir,
    )
    print(json.dumps({"status": "sent", "count": sent}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
