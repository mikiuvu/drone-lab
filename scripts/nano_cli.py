"""@file nano_cli.py
@brief VS Code 快捷任务与命令行共用的 LicheeRV Nano 编译清理、设备体检、SSH 下载部署与实机监控工具。
@note 与桌面实验台共用 config/local.json（保存 IP、端口、用户名与机号，绝不保存密码）
      及 config/known_hosts 主机公钥记录；按 Ctrl+C 退出实机监控时自动向板端发送 SIGTERM 安全停机。
"""

import argparse
import base64
import getpass
import hashlib
import json
import os
import re
import shlex
import shutil
import sys
import time
import uuid
from pathlib import Path

import paramiko

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from app.nano_auth import connect_nano_ssh, get_client_server_fingerprint, is_paired_fingerprint
from app.nano_discovery import discover_nano_boards, pair_nano_board
from app.nano_wifi import apply_wifi_config, format_wifi_summary, query_wifi_status

if sys.stdout is not None:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
if sys.stderr is not None:
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")

LOCAL_CONFIG_PATH = ROOT / "config" / "local.json"
KNOWN_HOSTS_PATH = ROOT / "config" / "known_hosts"
ONBOARD_BINARY_PATH = ROOT / "build" / "onboard-riscv64" / "drone-onboard"
REMOTE_ONBOARD_BINARY = "/tmp/drone-lab/drone-onboard"
CAMERA_BINARY_PATH = ROOT / "build" / "onboard-riscv64" / "drone-camera"
REMOTE_CAMERA_BINARY = "/tmp/drone-lab/drone-camera"
BOARD_MMF_LD_PATH = "/mnt/system/usr/lib:/mnt/system/usr/lib/3rd:/usr/bin/lib:/usr/bin/dl_lib:/usr/lib"


def load_local_config():
    """读取 config/local.json；文件不存在时返回默认配置字典。"""
    default = {
        "ssh": {"host": "", "port": 22, "user": "root"},
        "vehicle": 0,
        "dark": False,
    }
    if not LOCAL_CONFIG_PATH.exists():
        return default
    loaded = json.loads(LOCAL_CONFIG_PATH.read_text(encoding="utf-8-sig"))
    ssh = dict(default["ssh"])
    if isinstance(loaded.get("ssh"), dict):
        ssh.update(loaded["ssh"])
    loaded["ssh"] = ssh
    for key, value in default.items():
        loaded.setdefault(key, value)
    return loaded


def save_local_config(config):
    """将不含密码的连接配置写回 config/local.json。"""
    LOCAL_CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    clean_ssh = {
        "host": str(config["ssh"].get("host", "")).strip(),
        "port": int(config["ssh"].get("port", 22)),
        "user": str(config["ssh"].get("user", "root")).strip() or "root",
    }
    payload = dict(config)
    payload["ssh"] = clean_ssh
    payload.pop("password", None)
    LOCAL_CONFIG_PATH.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


class TerminalHostKeyPolicy(paramiko.MissingHostKeyPolicy):
    """首次连接未知 Nano 主机时，在交互终端展示 SHA256 指纹并由用户确认后保存。"""

    def missing_host_key(self, client, hostname, key):
        digest = hashlib.sha256(key.asbytes()).digest()
        fingerprint = "SHA256:" + base64.b64encode(digest).decode("ascii").rstrip("=")
        print(f"[安全确认] 首次连接主机 {hostname} ({key.get_name()})，指纹：{fingerprint}", flush=True)
        if not sys.stdin or not sys.stdin.isatty():
            raise paramiko.SSHException("非交互终端拒绝自动信任未知 SSH 主机密钥；请先在交互终端或实验台连接一次。")
        answer = input("确认这是你的 LicheeRV Nano 开发板并保存密钥吗？[y/N]: ").strip().lower()
        if answer not in ("y", "yes"):
            raise paramiko.SSHException("用户取消了 SSH 主机密钥确认。")
        client.get_host_keys().add(hostname, key.get_name(), key)
        KNOWN_HOSTS_PATH.parent.mkdir(parents=True, exist_ok=True)
        client.save_host_keys(str(KNOWN_HOSTS_PATH))


def resolve_ssh_target(args, config):
    """解析 SSH 目标地址、端口与用户名；支持 --discover 自动扫描在线开发板，未配置时回退扫描或交互输入。"""
    changed = False
    force_discover = bool(getattr(args, "discover", False))
    host = (args.host or config["ssh"].get("host", "")).strip()
    if force_discover or not host:
        boards = discover_nano_boards(ROOT, timeout_s=1.2)
        req_vehicle = getattr(args, "vehicle", None)
        if req_vehicle is not None:
            boards = [b for b in boards if b.get("vehicle_id") == int(req_vehicle)]
        if boards:
            chosen = boards[0]
            host = chosen["ip"]
            port = int(args.port or chosen.get("ssh_port") or config["ssh"].get("port", 22))
            user = (args.user or chosen.get("ssh_user") or config["ssh"].get("user", "root")).strip() or "root"
            print(f"[自动发现] 命中在线开发板：{chosen['display_label']}", flush=True)
            config["ssh"]["host"] = host
            config["ssh"]["port"] = port
            config["ssh"]["user"] = user
            if chosen.get("vehicle_id") is not None:
                config["vehicle"] = int(chosen["vehicle_id"])
            save_local_config(config)
            return host, port, user
        if force_discover:
            raise RuntimeError("局域网扫描未发现在线 Nano 开发板；请检查开发板供电、Wi-Fi 路由或使用 --host 指定地址。")
    if not host:
        if sys.stdin and sys.stdin.isatty():
            host = input("请输入 Nano 的 IP 地址（例如 192.168.42.1）: ").strip()
            changed = bool(host)
        if not host:
            raise RuntimeError("尚未配置 Nano IP 地址；请在 Drone Lab“设备与配网”填写，或在终端输入。")
    port = int(args.port or config["ssh"].get("port", 22))
    user = (args.user or config["ssh"].get("user", "root")).strip() or "root"
    if changed:
        config["ssh"]["host"] = host
        config["ssh"]["port"] = port
        config["ssh"]["user"] = user
        save_local_config(config)
    return host, port, user


def open_ssh_client(host, port, user, password=None):
    """建立到 Nano 的 SSH 连接：优先尝试本机 Ed25519 免密登录，仅在未配对时提示或读取密码。"""
    explicit_pwd = password if password is not None else os.environ.get("DRONE_NANO_PASSWORD")

    def _prompt_password():
        if sys.stdin and sys.stdin.isatty():
            return getpass.getpass(f"请输入 {user}@{host}:{port} 的 SSH 密码（首次配对后后续免密）: ")
        return None

    print(f"正在连接 {user}@{host}:{port} ...", flush=True)
    client = connect_nano_ssh(
        ROOT,
        host,
        port=port,
        user=user,
        password=explicit_pwd,
        password_provider=_prompt_password,
        missing_host_key_policy=TerminalHostKeyPolicy(),
        timeout=8,
        auth_timeout=10,
        banner_timeout=10,
        keepalive_s=10,
        ssh_client_factory=paramiko.SSHClient,
    )
    _, fp = get_client_server_fingerprint(client)
    if is_paired_fingerprint(ROOT, fp):
        print("已通过 Ed25519 免密认证连接。", flush=True)
    return client


def program_paths(program="onboard"):
    if program != "onboard":
        raise ValueError(f"不支持的程序目标：{program}")
    return ONBOARD_BINARY_PATH, REMOTE_ONBOARD_BINARY


def deploy_binary(client, persist=False, program="onboard"):
    """将本地交叉编译的程序上传至板端并校验 SHA-256。"""
    binary, remote = program_paths(program)
    if not binary.exists():
        raise RuntimeError(f"找不到编译产物：{binary}")

    _, stdout, stderr = client.exec_command("uname -m", timeout=8)
    arch = stdout.read().decode("utf-8", "replace").strip()
    if arch != "riscv64":
        raise RuntimeError(f"目标设备架构为 '{arch}'，而 {binary.name} 需要 riscv64 系统。")

    _, stdout, stderr = client.exec_command("mkdir -p /tmp/drone-lab", timeout=8)
    if stdout.channel.recv_exit_status() != 0:
        raise RuntimeError(stderr.read().decode("utf-8", "replace"))

    local_bytes = binary.read_bytes()
    expected_sha = hashlib.sha256(local_bytes).hexdigest()
    print(f"正在上传 {binary.name} ({len(local_bytes) / 1024:.1f} KiB) -> {remote} ...", flush=True)

    with client.open_sftp() as sftp:
        sftp.get_channel().settimeout(20)
        sftp.put(str(binary), remote + ".new")
        sftp.chmod(remote + ".new", 0o755)

    _, stdout, stderr = client.exec_command(
        f"mv {remote}.new {remote} && sha256sum {remote}",
        timeout=8,
    )
    if stdout.channel.recv_exit_status() != 0:
        raise RuntimeError(stderr.read().decode("utf-8", "replace"))

    remote_out = stdout.read().decode("utf-8", "replace").split()
    if not remote_out or remote_out[0] != expected_sha:
        raise RuntimeError("上传后远端 SHA-256 校验不一致，已中止。")

    print(f"下载与校验成功：{remote} (SHA256 前 12 位: {expected_sha[:12]})", flush=True)
    if persist:
        persistent_path = f"/root/{binary.name}"
        _, stdout, stderr = client.exec_command(
            f"cp -f {remote} {persistent_path} && chmod 755 {persistent_path}",
            timeout=8,
        )
        if stdout.channel.recv_exit_status() != 0:
            raise RuntimeError(stderr.read().decode("utf-8", "replace"))
        print(f"已同步写入持久路径：{persistent_path}", flush=True)
    if program == "onboard" and CAMERA_BINARY_PATH.exists():
        cam_bytes = CAMERA_BINARY_PATH.read_bytes()
        cam_sha = hashlib.sha256(cam_bytes).hexdigest()
        print(f"正在同步相机采集守护程序 {CAMERA_BINARY_PATH.name} ({len(cam_bytes) / 1024:.1f} KiB) -> {REMOTE_CAMERA_BINARY} ...", flush=True)
        with client.open_sftp() as sftp:
            sftp.get_channel().settimeout(20)
            sftp.put(str(CAMERA_BINARY_PATH), REMOTE_CAMERA_BINARY + ".new")
            sftp.chmod(REMOTE_CAMERA_BINARY + ".new", 0o755)
        _, c_out, c_err = client.exec_command(
            f"mv {REMOTE_CAMERA_BINARY}.new {REMOTE_CAMERA_BINARY} && sha256sum {REMOTE_CAMERA_BINARY}",
            timeout=8,
        )
        if c_out.channel.recv_exit_status() != 0:
            raise RuntimeError(c_err.read().decode("utf-8", "replace"))
        got_sha = c_out.read().decode("utf-8", "replace").split()
        if not got_sha or got_sha[0] != cam_sha:
            raise RuntimeError("drone-camera 上传后 SHA-256 校验不一致。")
        if persist:
            _, p_out, _ = client.exec_command(f"cp -f {REMOTE_CAMERA_BINARY} /root/drone-camera && chmod 755 /root/drone-camera", timeout=8)
            p_out.channel.recv_exit_status()


def onboard_bundle(config_path):
    """打包机载配置引用的地图与网格，并改用包内路径。"""
    config_path = Path(config_path).resolve()
    config = json.loads(config_path.read_text(encoding="utf-8"))
    files = {}
    geometry = config
    geometry_root = config_path.parent
    if config.get("map"):
        map_path = (config_path.parent / config["map"]).resolve()
        geometry = json.loads(map_path.read_text(encoding="utf-8"))
        geometry_root = map_path.parent
        config["map"] = "map.json"
    if config.get("terrain"):
        files["terrain.bin"] = (config_path.parent / config["terrain"]).resolve(strict=True)
        config["terrain"] = "terrain.bin"
    elif "terrain_triangles_file" in geometry:
        files["terrain.bin"] = (geometry_root / geometry["terrain_triangles_file"]).resolve(strict=True)
        geometry["terrain_triangles_file"] = "terrain.bin"
    if isinstance(config.get("vision"), dict) and config["vision"].get("config_file"):
        vis_cfg_path = (config_path.parent / config["vision"]["config_file"]).resolve(strict=True)
        files["vision.json"] = vis_cfg_path
        config["vision"]["config_file"] = "vision.json"
    if geometry is not config:
        files["map.json"] = (json.dumps(geometry, ensure_ascii=False) + "\n").encode("utf-8")
    files["onboard.json"] = (json.dumps(config, ensure_ascii=False) + "\n").encode("utf-8")
    return files


def deploy_onboard_config(client, config_path):
    files = onboard_bundle(config_path)
    directory = f"/tmp/drone-lab/onboard-config-{uuid.uuid4().hex}"
    remote_config = directory + "/onboard.json"
    with client.open_sftp() as sftp:
        sftp.get_channel().settimeout(30)
        sftp.mkdir(directory, 0o700)
        for name, value in files.items():
            path = directory + "/" + name
            if isinstance(value, Path):
                sftp.put(str(value), path)
            else:
                with sftp.open(path, "wb") as output:
                    output.write(value)
    _, stdout, stderr = client.exec_command(
        "LD_LIBRARY_PATH=/usr/bin/lib:/usr/bin/dl_lib:/mnt/system/lib:/mnt/system/usr/lib:/usr/lib " + shlex.join([REMOTE_ONBOARD_BINARY, "--check-config", "--config", remote_config]), timeout=30
    )
    if stdout.channel.recv_exit_status() != 0:
        raise RuntimeError(stderr.read().decode("utf-8", "replace"))
    print(f"定位配置校验通过：{remote_config}", flush=True)
    return remote_config


def format_onboard_summary(record):
    if record.get("type") == "tof_frame":
        distances = record.get("distance_mm", [])
        valid_zones = [
            d for d, v in zip(distances, record.get("valid", [])) if v and d > 0
        ]
        span = f"{min(valid_zones)}..{max(valid_zones)} mm" if valid_zones else "无有效区"
        return (
            f"[ToF #{record.get('sensor', 0)}] "
            f"有效区={len(valid_zones):>2}/{len(distances)} | 范围={span:<16} | 时钟同步={int(bool(record.get('time_sync')))}"
        )
    if record.get("type") == "vision":
        if record.get("pnp_valid"):
            body = ", ".join(f"{axis:+.3f}" for axis in record["body_flu_m"])
            return (
                f"[NPU 视觉 帧={record.get('sequence', 0):>5}] "
                f"检出={record.get('detections', 0)} | 类别={record.get('class_id')} 颜色={record.get('color_id')} "
                f"置信度={record.get('score', 0.0):.2f} | 机体FLU=({body}) m | "
                f"耗时={record.get('compute_ms', 0.0):.1f}+{record.get('pnp_ms', 0.0):.1f} ms"
            )
        return (
            f"[NPU 视觉 帧={record.get('sequence', 0):>5}] "
            f"检出={record.get('detections', 0)} | 无有效 PnP | 耗时={record.get('compute_ms', 0.0):.1f} ms"
        )
    if record.get("type") == "vision_resource":
        return (
            f"[算力分配 rev={record.get('revision', 0)}] "
            f"模式={record.get('preset')} ({record.get('armor_share_pct', 0.0):.0f}% 装甲板) | "
            f"Armor={'开' if record.get('armor_enabled') else '关'}"
            f"({record.get('armor_max_hz', 0.0):.1f}Hz, nice={record.get('armor_nice', 0)}) | "
            f"AprilTag={'开' if record.get('apriltag_enabled') else '关'}"
            f"({record.get('apriltag_max_hz', 0.0):.1f}Hz, nice={record.get('apriltag_nice', 0)}) | "
            f"来源={record.get('source', '')}"
        )
    if record.get("type") == "apriltag":
        tid = record.get("tag_id", -1)
        if tid >= 0 and "yaw_obs_deg" in record:
            cam = record.get("camera_rdf_m", [0.0, 0.0, 0.0])
            return (
                f"[AprilTag 帧={record.get('sequence', 0):>5}] "
                f"ID={tid} | Yaw={record.get('yaw_obs_deg', 0.0):+.1f}° | "
                f"RP误差={record.get('imu_rp_err_deg', 0.0):.1f}° | Z={cam[2]:.2f} m | "
                f"采纳={int(bool(record.get('accepted')))} ({record.get('calibration_mode', 'none')}) | "
                f"耗时={record.get('compute_ms', 0.0):.1f} ms"
            )
        return (
            f"[AprilTag 帧={record.get('sequence', 0):>5}] "
            f"检出={record.get('detections', 0)} | 耗时={record.get('compute_ms', 0.0):.1f} ms"
        )
    position = ", ".join(f"{axis:+.3f}" for axis in record["position_m"])
    vis_done = f" | 视觉帧={record['vision_completed']}" if "vision_completed" in record else ""
    tag_done = (
        f" | Tag帧={record['apriltag_completed']}(对齐={int(bool(record.get('apriltag_aligned')))})"
        if "apriltag_completed" in record
        else ""
    )
    return (
        f"[定位] ENU=({position}) m | XY={int(record['xy_valid'])} "
        f"| Z={int(record['z_valid'])} | 时钟同步={int(record['time_sync'])} "
        f"| IMU 零偏={int(record['imu_bias_ready'])}{vis_done}{tag_done}"
    )


def cmd_clean(_args):
    """清理 Nano 交叉编译目录与 WSL 原生测试构建目录。"""
    build_root = (ROOT / "build").resolve()
    targets = [build_root / "nano-riscv64", build_root / "native"]
    removed = 0
    for target in targets:
        resolved = target.resolve()
        if build_root not in resolved.parents:
            raise RuntimeError(f"拒绝清理越界目录：{resolved}")
        if resolved.exists():
            shutil.rmtree(resolved)
            print(f"已清理：{resolved}", flush=True)
            removed += 1
    if removed == 0:
        print("构建目录本就干净，无需清理。", flush=True)
    return 0


def cmd_inspect(args):
    """检查 Nano 连接、系统版本、外设节点与机载进程状态。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    try:
        _, binary_path = program_paths(args.program)
        name = Path(binary_path).name
        process_pattern = "[d]" + name[1:]
        query = (
            "echo '=== 系统架构 ==='; uname -a; "
            "echo '=== 可用外设节点 ==='; ls -1 /dev/i2c-* /dev/ttyS* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true; "
            f"echo '=== 运行中的 {name} 进程 ==='; ps | grep '{process_pattern}' || echo '(无运行实例)'"
        )
        _, stdout, stderr = client.exec_command(query, timeout=10)
        text = stdout.read().decode("utf-8", "replace")
        err = stderr.read().decode("utf-8", "replace")
        print(text.rstrip(), flush=True)
        if err.strip():
            print(err.rstrip(), file=sys.stderr, flush=True)
        wifi = query_wifi_status(client)
        print("\n=== 无线 Wi-Fi 与网卡地址 ===", flush=True)
        print(format_wifi_summary(wifi), flush=True)
        return 0
    finally:
        client.close()


def cmd_deploy(args):
    """上传并校验编译好的程序和可选机载配置。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    try:
        deploy_binary(client, persist=args.persist, program=args.program)
        if args.program == "onboard" and args.config:
            deploy_onboard_config(client, args.config)
        return 0
    finally:
        client.close()


def cmd_stop(args):
    """向板端运行中的 drone-onboard / drone-camera 发送 SIGTERM 安全停机。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    try:
        stop_cmd = (
            "for exe in /proc/[0-9]*/exe; do "
            "target=$(readlink \"$exe\" 2>/dev/null) || continue; "
            f"case \"$target\" in '{REMOTE_ONBOARD_BINARY}'*|'{REMOTE_CAMERA_BINARY}'*) "
            "pid=${exe#/proc/}; pid=${pid%/exe}; kill -TERM \"$pid\" 2>/dev/null || true ;; "
            "esac; done"
        )
        _, stdout, stderr = client.exec_command(stop_cmd, timeout=8)
        print(stdout.read().decode("utf-8", "replace").rstrip(), flush=True)
        err = stderr.read().decode("utf-8", "replace")
        if err.strip():
            print(err.rstrip(), file=sys.stderr, flush=True)
        return stdout.channel.recv_exit_status()
    finally:
        client.close()


def cmd_run(args):
    """在板端启动 drone-onboard 并实时监控遥测与诊断日志，按 Ctrl+C 安全停机。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    _, remote = program_paths(args.program)
    local_config = args.config or ROOT / "onboard" / "config" / "onboard_example.json"

    client = open_ssh_client(host, port, user, args.password)
    channel = None
    remote_pid = None
    try:
        if args.deploy:
            deploy_binary(client, persist=args.persist, program=args.program)
        else:
            _, stdout, _ = client.exec_command(f"test -x {shlex.quote(remote)}", timeout=5)
            if stdout.channel.recv_exit_status() != 0:
                print("板端尚未部署可执行文件，正在自动上传...", flush=True)
                deploy_binary(client, persist=args.persist, program=args.program)

        remote_config = deploy_onboard_config(client, local_config)
        cli_args = ["--config", remote_config, "--stdout-log"]

        env_prefix = "LD_LIBRARY_PATH=/usr/bin/lib:/usr/bin/dl_lib:/mnt/system/lib:/mnt/system/usr/lib:/usr/lib "
        remote_cmd = "echo DRONELAB_PID:$$; exec env " + env_prefix + shlex.join([remote] + cli_args)
        print(f"启动 {Path(remote).name}：{shlex.join([remote] + cli_args)}", flush=True)
        print("按 Ctrl+C 可随时向 Nano 发送停机信号并安全退出。\n", flush=True)

        channel = client.get_transport().open_session(timeout=8)
        channel.exec_command(remote_cmd)

        pending_out = b""
        pending_err = b""
        last_rx = time.monotonic()
        receive_timeout = 95

        while True:
            if not client.get_transport().is_active():
                raise RuntimeError("SSH 连接意外断开。")
            if channel.recv_ready():
                pending_out += channel.recv(32768)
                last_rx = time.monotonic()
                while b"\n" in pending_out:
                    line, pending_out = pending_out.split(b"\n", 1)
                    if line.startswith(b"DRONELAB_PID:"):
                        remote_pid = int(line.split(b":", 1)[1])
                        continue
                    if not line.strip():
                        continue
                    receive_timeout = 15
                    if args.raw:
                        print(line.decode("utf-8", "replace"), flush=True)
                    else:
                        print(format_onboard_summary(json.loads(line)), flush=True)
            if channel.recv_stderr_ready():
                pending_err += channel.recv_stderr(16384)
                last_rx = time.monotonic()
                while b"\n" in pending_err:
                    line, pending_err = pending_err.split(b"\n", 1)
                    print(f"[Nano 诊断] {line.decode('utf-8', 'replace')}", flush=True)

            if (
                channel.exit_status_ready()
                and not channel.recv_ready()
                and not channel.recv_stderr_ready()
            ):
                exit_code = channel.recv_exit_status()
                if pending_err.strip():
                    print(f"[Nano 诊断] {pending_err.decode('utf-8', 'replace').rstrip()}", flush=True)
                if exit_code != 0:
                    print(f"\n进程异常退出，退出码：{exit_code}", file=sys.stderr, flush=True)
                return exit_code

            if time.monotonic() - last_rx > receive_timeout:
                raise RuntimeError(f"连续 {receive_timeout} 秒未收到板端输出，请检查网络连接与传感器供电。")
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，正在通知 Nano 安全停机并退出...", flush=True)
        return 0
    finally:
        if channel is not None:
            if remote_pid is not None and not channel.exit_status_ready():
                try:
                    _, out, _ = client.exec_command(f"kill -TERM {int(remote_pid)}", timeout=4)
                    out.channel.recv_exit_status()
                except Exception:
                    pass
            channel.close()
        client.close()


def cmd_vision_test(args):
    """在真实 Nano 开发板的硬件 TPU 上对实拍帧执行 NPU 检测与四角点 PnP 上板自检。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    remote_cfg_path = "/tmp/drone-lab/live_vision_selftest.json"
    try:
        if args.deploy:
            deploy_binary(client, persist=args.persist, program="onboard")
        else:
            _, stdout, _ = client.exec_command(
                f"test -x {shlex.quote(REMOTE_ONBOARD_BINARY)} && test -x {shlex.quote(REMOTE_CAMERA_BINARY)}",
                timeout=5,
            )
            if stdout.channel.recv_exit_status() != 0:
                deploy_binary(client, persist=args.persist, program="onboard")

        find_cmd = (
            "model=$(find /root -name 'candidate-c.cvimodel' 2>/dev/null | head -n 1); "
            "if [ -z \"$model\" ]; then model=$(find /root -name '*.cvimodel' 2>/dev/null | head -n 1); fi; "
            "frames=$(find /root/codex-bench -name 'frame_*.ppm' 2>/dev/null | sort | head -n 5); "
            "if [ -z \"$frames\" ]; then frames=$(find /root -name '*.ppm' 2>/dev/null | sort | head -n 5); fi; "
            "echo \"MODEL=$model\"; echo \"$frames\""
        )
        _, stdout, _ = client.exec_command(find_cmd, timeout=10)
        lines = [item.strip() for item in stdout.read().decode("utf-8", "replace").splitlines() if item.strip()]
        model_path = args.model or (lines[0].split("=", 1)[1] if lines and lines[0].startswith("MODEL=") else "")

        frames = []
        if args.image:
            frames = [args.image]
        elif not getattr(args, "offline", False):
            live_ppm = "/tmp/drone-lab/latest_camera.ppm"
            cap_cmd = f"LD_LIBRARY_PATH={BOARD_MMF_LD_PATH} {shlex.quote(REMOTE_CAMERA_BINARY)} --once --output {live_ppm}"
            _, c_out, c_err = client.exec_command(cap_cmd, timeout=15)
            if c_out.channel.recv_exit_status() == 0:
                print(f"已从板载 MIPI 摄像头 (GC4653) 实拍抓取最新图像：{live_ppm}", flush=True)
                frames = [live_ppm]
                logs_dir = ROOT / "logs"
                logs_dir.mkdir(parents=True, exist_ok=True)
                local_ppm = logs_dir / "latest_live_camera.ppm"
                with client.open_sftp() as sftp:
                    sftp.get(live_ppm, str(local_ppm))
                print(f"已同步保存实拍原图到本地：{local_ppm}", flush=True)
            else:
                print("[提示] 未抓到实时摄像头画面，回退使用板端测试帧：" + c_err.read().decode("utf-8", "replace").strip(), flush=True)
        if not frames:
            frames = [item for item in lines[1:] if item.endswith(".ppm")]
        if not model_path:
            raise RuntimeError("板端未找到 .cvimodel 模型文件，请通过 --model 指定板端模型路径。")
        if not frames:
            raise RuntimeError("板端未找到测试用 .ppm 图像，请通过 --image 指定板端图像路径。")

        cfg = json.loads((ROOT / "onboard" / "config" / "onboard_vision_example.json").read_text(encoding="utf-8"))
        cfg["vision"]["enabled"] = True
        cfg["vision"]["model_path"] = model_path
        cfg["vision"]["library_path"] = "/usr/bin/lib/libcviruntime.so"
        cfg["vision"]["my_color"] = 2

        with client.open_sftp() as sftp:
            with sftp.open(remote_cfg_path, "w") as out_file:
                out_file.write(json.dumps(cfg, indent=2))

        frame_flags = []
        for frame in frames:
            frame_flags += ["--vision-self-test", frame]
        run_cmd = (
            "LD_LIBRARY_PATH=/usr/bin/lib:/usr/bin/dl_lib:/mnt/system/lib:/mnt/system/usr/lib:/usr/lib "
            + shlex.join([REMOTE_ONBOARD_BINARY, "--config", remote_cfg_path] + frame_flags)
        )
        print(f"使用板端模型：{model_path}", flush=True)
        print(f"测试帧数量  ：{len(frames)} 帧\n", flush=True)
        _, stdout, stderr = client.exec_command(run_cmd, timeout=30)
        code = stdout.channel.recv_exit_status()
        err_text = stderr.read().decode("utf-8", "replace").strip()
        out_text = stdout.read().decode("utf-8", "replace").strip()
        if err_text:
            for line in err_text.splitlines():
                print(f"[TPU 运行库] {line}", flush=True)
        if out_text:
            for line in out_text.splitlines():
                print(format_onboard_summary(json.loads(line)) if not args.raw else line, flush=True)
        return code
    finally:
        try:
            client.exec_command(f"rm -f {shlex.quote(remote_cfg_path)}", timeout=5)
        except Exception:
            pass
        client.close()


def build_parser():
    """构造命令行子命令解析器。"""
    parser = argparse.ArgumentParser(description="LicheeRV Nano 编译清理、部署下载与实机调试工具")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("clean", help="清理 build/nano-riscv64 与 build/native 构建目录")

    for name, help_text in (
        ("inspect", "检查 Nano SSH 连接、架构与板端外设列表"),
        ("deploy", "将编译好的 drone-onboard 上传到 Nano 并校验 SHA-256"),
        ("run", "在 Nano 上运行 drone-onboard 并实时监控遥测与诊断日志"),
        ("stop", "停止板端后台运行的机载主控与相机守护进程"),
        ("vision-test", "在板端硬件 TPU 上执行真机 NPU 视觉检测与四角点 PnP 自检"),
    ):
        item = sub.add_parser(name, help=help_text)
        item.add_argument("--program", choices=("onboard",), default="onboard", help="目标程序（默认 onboard）")
        item.add_argument("--host", help="覆盖 config/local.json 中的 Nano IP 地址")
        item.add_argument("--port", type=int, help="SSH 端口（默认 22）")
        item.add_argument("--user", help="SSH 用户名（默认 root）")
        item.add_argument("--password", help="SSH 密码（默认交互输入或读取 DRONE_NANO_PASSWORD）")
        item.add_argument("--discover", action="store_true", help="无需填 IP，先自动扫描局域网在线 Nano 并连接")
        if name in ("deploy", "run"):
            item.add_argument("--persist", action="store_true", help="同时备份一份到 /root")
            item.add_argument("--config", type=Path, help="机载主控程序的 JSON 配置文件")
        if name == "vision-test":
            item.add_argument("--deploy", action="store_true", help="测试前先上传最新编译产物")
            item.add_argument("--persist", action="store_true", help="同时备份一份到 /root")
            item.add_argument("--model", help="指定板端 .cvimodel 路径（默认自动查找）")
            item.add_argument("--image", help="指定板端 .ppm 测试图路径")
            item.add_argument("--offline", action="store_true", help="跳过物理摄像头实拍，直接使用板端离线测试帧")
            item.add_argument("--raw", action="store_true", help="直接打印原始 JSONL")
        if name == "run":
            item.add_argument("--deploy", action="store_true", help="启动前先上传并校验最新编译产物")
            item.add_argument("--raw", action="store_true", help="直接打印原始 JSONL 而不转为中文摘要")

    wifi_cmd = sub.add_parser("wifi", help="查询或配置 Nano 无线 Wi-Fi（STA 连热点 / AP 自发热点）")
    wifi_cmd.add_argument("--mode", choices=("status", "sta", "ap"), default="status", help="status 查询，sta 连外部路由器/热点，ap 自发热点")
    wifi_cmd.add_argument("--ssid", help="Wi-Fi 名称（SSID）")
    wifi_cmd.add_argument("--psk", default="", help="Wi-Fi WPA2 密码（AP 模式必填 8–63 位）")
    wifi_cmd.add_argument("--prefix", default="192.168.42", help="AP 模式三段式网段前缀（默认 192.168.42，板端 IP 为 .1）")
    wifi_cmd.add_argument("--host", help="覆盖 config/local.json 中的 Nano IP 地址")
    wifi_cmd.add_argument("--port", type=int, help="SSH 端口（默认 22）")
    wifi_cmd.add_argument("--user", help="SSH 用户名（默认 root）")
    wifi_cmd.add_argument("--password", help="SSH 密码（默认交互输入或读取 DRONE_NANO_PASSWORD）")
    wifi_cmd.add_argument("--discover", action="store_true", help="自动扫描在线 Nano 并连接")

    pair_cmd = sub.add_parser("pair", help="一键免密配对（写入 Ed25519 公钥、绑定主机指纹并部署开机 UDP 发现信标）")
    pair_cmd.add_argument("--vehicle", type=int, help="绑定到该开发板的无人机编号（0–245，默认沿用 config/local.json）")
    pair_cmd.add_argument("--no-beacon", action="store_true", help="仅配置 SSH 免密公钥，不安装开机 UDP 发现信标")
    pair_cmd.add_argument("--host", help="覆盖 config/local.json 中的 Nano IP 地址")
    pair_cmd.add_argument("--port", type=int, help="SSH 端口（默认 22）")
    pair_cmd.add_argument("--user", help="SSH 用户名（默认 root）")
    pair_cmd.add_argument("--password", help="首次连接使用的 SSH 密码")
    pair_cmd.add_argument("--discover", action="store_true", help="自动扫描在线 Nano 并执行配对")

    disc_cmd = sub.add_parser("discover", help="自动扫描 USB 虚拟网卡（10.x.y.1）、mDNS 与局域网中的在线 Nano 开发板")
    disc_cmd.add_argument("--timeout", type=float, default=1.2, help="扫描等待时间（秒，默认 1.2）")
    disc_cmd.add_argument("--usb", action="store_true", help="仅探测通过 USB 虚拟网卡直连本机的新板或已配对板")
    disc_cmd.add_argument("--vehicle", type=int, help="仅筛选指定无人机编号的开发板")
    disc_cmd.add_argument("--use", action="store_true", help="将扫描到的首选开发板地址自动写入 config/local.json")
    disc_cmd.add_argument("--json", action="store_true", help="按 JSON 数组输出完整扫描结果")

    return parser


def cmd_wifi(args):
    """查询或配置 Nano 板载 AIC8800 无线网卡（STA 连路由器 / AP 自发热点）。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    try:
        if args.mode == "status":
            status = query_wifi_status(client)
            print("=== Nano 无线网络状态 ===", flush=True)
            print(format_wifi_summary(status), flush=True)
            return 0
        ssid = (args.ssid or "").strip()
        if not ssid and sys.stdin and sys.stdin.isatty():
            ssid = input("请输入 Wi-Fi 名称 (SSID): ").strip()
        psk = args.psk
        if not psk and sys.stdin and sys.stdin.isatty():
            psk = getpass.getpass("请输入 Wi-Fi 密码（开放 STA 网络直接回车，AP 热点须 8 位以上）: ")
        print(f"正在写入 /boot/wifi.{args.mode} 并重启无线服务 ...", flush=True)
        status = apply_wifi_config(client, args.mode, ssid, psk, ipv4_prefix=args.prefix)
        print("\n=== 无线配置已生效 ===", flush=True)
        print(format_wifi_summary(status), flush=True)
        if status["wlan_ip"]:
            print(f"\n拔掉 USB 后，电脑处于同一无线网络即可直接连接：{status['wlan_ip']}", flush=True)
        return 0
    finally:
        client.close()


def cmd_pair(args):
    """向开发板写入本机 Ed25519 公钥、记录主机指纹并安装开机局域网发现信标。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    veh = int(args.vehicle if args.vehicle is not None else config.get("vehicle", 0))
    client = open_ssh_client(host, port, user, args.password)
    try:
        result = pair_nano_board(
            client,
            ROOT,
            host=host,
            port=port,
            user=user,
            vehicle_id=veh,
            install_beacon=not args.no_beacon,
            verify_key_login=True,
        )
    finally:
        client.close()

    config["ssh"]["host"] = host
    config["ssh"]["port"] = port
    config["ssh"]["user"] = user
    config["vehicle"] = veh
    save_local_config(config)

    beacon = result.get("beacon", {})
    beacon_txt = (
        "已安装并运行 (/etc/init.d/S95drone-beacon)"
        if beacon.get("running")
        else (beacon.get("reason") or "未安装")
    )
    print("\n=== Nano 免密配对与发现信标配置完成 ===", flush=True)
    print(f"开发板主机名 : {result['hostname'] or '未知'}", flush=True)
    print(f"无人机编号   : #{result['vehicle_id']}", flush=True)
    print(f"网卡 MAC     : {result['mac'] or '未知'}", flush=True)
    print(f"SSH 主机指纹 : {result['fingerprint'] or '未知'}", flush=True)
    print(f"wlan0 无线IP : {result['wlan_ip'] or '(当前未关联 Wi-Fi)'}", flush=True)
    print(f"免密回连自检 : {'通过 (后续所有连接免输密码)' if result['key_verified'] else '未验证'}", flush=True)
    print(f"UDP 发现信标 : {beacon_txt}", flush=True)
    return 0


def cmd_discover(args):
    """自动发现 USB 直连及局域网中的 LicheeRV Nano 开发板。"""
    boards = discover_nano_boards(
        ROOT,
        timeout_s=max(0.3, float(args.timeout)),
        usb_only=bool(getattr(args, "usb", False)),
    )
    if args.vehicle is not None:
        boards = [b for b in boards if b.get("vehicle_id") == int(args.vehicle)]
    if args.json:
        print(json.dumps(boards, ensure_ascii=False, indent=2), flush=True)
    else:
        if not boards:
            print("未发现在线 Nano 开发板（请确认开发板已上电并与电脑处于同一路由器/热点网段）。", flush=True)
            return 1
        print(f"=== 共发现 {len(boards)} 个可达 Nano 端点 ===", flush=True)
        for idx, item in enumerate(boards, start=1):
            print(f"  [{idx}] {item['display_label']}", flush=True)
    if args.use and boards:
        chosen = boards[0]
        config = load_local_config()
        config["ssh"]["host"] = chosen["ip"]
        config["ssh"]["port"] = int(chosen.get("ssh_port") or 22)
        config["ssh"]["user"] = str(chosen.get("ssh_user") or "root")
        if chosen.get("vehicle_id") is not None:
            config["vehicle"] = int(chosen["vehicle_id"])
        save_local_config(config)
        if not args.json:
            print(f"\n已将首选地址写入 config/local.json：{chosen['ssh_user']}@{chosen['ip']}:{chosen['ssh_port']}", flush=True)
    return 0


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    dispatch = {
        "clean": cmd_clean,
        "inspect": cmd_inspect,
        "deploy": cmd_deploy,
        "run": cmd_run,
        "stop": cmd_stop,
        "vision-test": cmd_vision_test,
        "wifi": cmd_wifi,
        "pair": cmd_pair,
        "discover": cmd_discover,
    }
    try:
        return dispatch[args.command](args)
    except Exception as exc:
        print(f"错误：{exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
