"""@file nano_cli.py
@brief VS Code 快捷任务与命令行共用的 LicheeRV Nano 编译清理、设备体检、SSH 下载部署与实机监控工具。
@note 与桌面实验台共用 config/local.json（保存 IP、端口、用户名与传感器参数，绝不保存密码）
      及 config/known_hosts 主机公钥记录；按 Ctrl+C 退出实机监控时自动向板端发送 SIGTERM 关停激光测距。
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
from pathlib import Path

import paramiko

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from app.data import valid_distances, validate_record
from app.workers import sensor_arguments

if sys.stdout is not None:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
if sys.stderr is not None:
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")

LOCAL_CONFIG_PATH = ROOT / "config" / "local.json"
KNOWN_HOSTS_PATH = ROOT / "config" / "known_hosts"
BINARY_PATH = ROOT / "build" / "nano-riscv64" / "drone-nano"
REMOTE_BINARY = "/tmp/drone-lab/drone-nano"


def load_local_config():
    """读取 config/local.json；文件不存在时返回默认配置字典。"""
    default = {
        "ssh": {"host": "", "port": 22, "user": "root"},
        "sensors": [],
        "hz": 10,
        "vehicle": 0,
        "tty": "",
        "baud": 115200,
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
    """将不含密码的连接与传感器配置写回 config/local.json。"""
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


def format_record_summary(record):
    """将单条已校验的 JSONL 采集记录格式化为终端易读的一行中文监控摘要。"""
    kind = record.get("type")
    if kind == "tof":
        valid = valid_distances(record)
        zones = record.get("distance_mm", [])
        center = f"{zones[27]} mm" if len(zones) > 27 else "N/A"
        span = f"{min(valid)}..{max(valid)} mm" if valid else "无有效目标"
        return (
            f"[ToF #{record['sensor']} 帧={record['sequence']:>5}] "
            f"有效区={len(valid):>2}/64 | 中心参考={center:>8} | 范围={span:<16} | "
            f"温度={record.get('temperature_c', 0):>2}°C | I2C读耗时={record.get('data_read_us', 0) / 1000.0:.2f} ms"
        )
    if kind == "attitude":
        return (
            f"[飞控姿态 seq={record.get('mavlink_sequence', 0):>3}] "
            f"Roll={record['roll_deg']:+7.2f}° | Pitch={record['pitch_deg']:+7.2f}° | Yaw={record['yaw_deg']:+7.2f}°"
        )
    if kind == "heartbeat":
        state = "已解锁(ARMED)" if record.get("armed") else "已上锁(DISARMED)"
        return f"[飞控心跳 seq={record.get('mavlink_sequence', 0):>3}] 状态={state} | 自驾仪类型={record.get('autopilot')}"
    return json.dumps(record, ensure_ascii=False)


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
    """解析 SSH 目标地址、端口与用户名；若未配置且处于交互终端则引导输入并记住。"""
    changed = False
    host = (args.host or config["ssh"].get("host", "")).strip()
    if not host:
        if sys.stdin and sys.stdin.isatty():
            host = input("请输入 Nano 的 IP 地址（例如 192.168.42.1）: ").strip()
            changed = bool(host)
        if not host:
            raise RuntimeError("尚未配置 Nano IP 地址；请在 Drone Lab“② Nano 连接与部署”填写，或在终端输入。")
    port = int(args.port or config["ssh"].get("port", 22))
    user = (args.user or config["ssh"].get("user", "root")).strip() or "root"
    if changed:
        config["ssh"]["host"] = host
        config["ssh"]["port"] = port
        config["ssh"]["user"] = user
        save_local_config(config)
    return host, port, user


def resolve_sensor_config(config):
    """确保至少配置了 1 颗传感器；若 config/local.json 为空则在交互终端引导设置。"""
    if config.get("sensors"):
        return config
    if not sys.stdin or not sys.stdin.isatty():
        raise RuntimeError("config/local.json 中尚未配置传感器；请先在实验台选择 I2C 总线或传入配置。")
    print("[传感器配置] 当前尚未保存 ToF 传感器总线参数，直接回车可使用括号内默认值：", flush=True)
    bus = input("  第 1 颗传感器 I2C 总线 [/dev/i2c-1]: ").strip() or "/dev/i2c-1"
    addr = input("  第 1 颗传感器 7 位地址 [0x29]: ").strip() or "0x29"
    config["sensors"] = [{"bus": bus, "address": addr}]
    save_local_config(config)
    return config


def open_ssh_client(host, port, user, password=None):
    """建立到 Nano 的 SSH 连接；必要时在交互终端提示输入密码。"""
    client = paramiko.SSHClient()
    KNOWN_HOSTS_PATH.parent.mkdir(parents=True, exist_ok=True)
    if KNOWN_HOSTS_PATH.exists():
        client.load_host_keys(str(KNOWN_HOSTS_PATH))
    client.set_missing_host_key_policy(TerminalHostKeyPolicy())

    pwd = password if password is not None else os.environ.get("DRONE_NANO_PASSWORD")
    if pwd is None and sys.stdin and sys.stdin.isatty():
        pwd = getpass.getpass(f"请输入 {user}@{host}:{port} 的 SSH 密码（若无密码直接回车）: ")

    print(f"正在连接 {user}@{host}:{port} ...", flush=True)
    client.connect(
        host,
        port=port,
        username=user,
        password=pwd or None,
        timeout=8,
        auth_timeout=10,
        banner_timeout=10,
        look_for_keys=False,
        allow_agent=False,
    )
    client.get_transport().set_keepalive(10)
    return client


def deploy_binary(client, persist=False):
    """将本地交叉编译出的 drone-nano 安全上传至板端并校验 SHA-256。"""
    if not BINARY_PATH.exists():
        raise RuntimeError(f"找不到编译产物：{BINARY_PATH}\n请先运行“编译 Nano 采集程序”任务。")

    _, stdout, stderr = client.exec_command("uname -m", timeout=8)
    arch = stdout.read().decode("utf-8", "replace").strip()
    if arch != "riscv64":
        raise RuntimeError(f"目标设备架构为 '{arch}'，而 drone-nano 需要 riscv64 系统。")

    _, stdout, stderr = client.exec_command("mkdir -p /tmp/drone-lab", timeout=8)
    if stdout.channel.recv_exit_status() != 0:
        raise RuntimeError(stderr.read().decode("utf-8", "replace"))

    local_bytes = BINARY_PATH.read_bytes()
    expected_sha = hashlib.sha256(local_bytes).hexdigest()
    print(f"正在上传 {BINARY_PATH.name} ({len(local_bytes) / 1024:.1f} KiB) -> {REMOTE_BINARY} ...", flush=True)

    with client.open_sftp() as sftp:
        sftp.get_channel().settimeout(20)
        sftp.put(str(BINARY_PATH), REMOTE_BINARY + ".new")
        sftp.chmod(REMOTE_BINARY + ".new", 0o755)

    _, stdout, stderr = client.exec_command(
        f"mv {REMOTE_BINARY}.new {REMOTE_BINARY} && sha256sum {REMOTE_BINARY}",
        timeout=8,
    )
    if stdout.channel.recv_exit_status() != 0:
        raise RuntimeError(stderr.read().decode("utf-8", "replace"))

    remote_out = stdout.read().decode("utf-8", "replace").split()
    if not remote_out or remote_out[0] != expected_sha:
        raise RuntimeError("上传后远端 SHA-256 校验不一致，已中止。")

    print(f"下载与校验成功：{REMOTE_BINARY} (SHA256 前 12 位: {expected_sha[:12]})", flush=True)
    if persist:
        _, stdout, stderr = client.exec_command(
            f"cp -f {REMOTE_BINARY} /root/drone-nano && chmod 755 /root/drone-nano",
            timeout=8,
        )
        if stdout.channel.recv_exit_status() != 0:
            raise RuntimeError(stderr.read().decode("utf-8", "replace"))
        print("已同步写入持久路径：/root/drone-nano（断电重启后仍保留）", flush=True)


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
    """检查 Nano 连接、系统版本、I2C/UART 设备节点与采集进程状态。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    try:
        query = (
            "echo '=== 系统架构 ==='; uname -a; "
            "echo '=== 可用外设节点 ==='; ls -1 /dev/i2c-* /dev/ttyS* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true; "
            "echo '=== 运行中的 drone-nano 进程 ==='; ps | grep '[d]rone-nano' || echo '(无运行实例)'"
        )
        _, stdout, stderr = client.exec_command(query, timeout=10)
        text = stdout.read().decode("utf-8", "replace")
        err = stderr.read().decode("utf-8", "replace")
        print(text.rstrip(), flush=True)
        if err.strip():
            print(err.rstrip(), file=sys.stderr, flush=True)
        devices = re.findall(r"/dev/(?:i2c-[0-9]+|tty[A-Za-z0-9]+)", text)
        if not any(d.startswith("/dev/i2c-") for d in devices):
            print("\n[提示] 未检测到 /dev/i2c-* 总线节点，请检查板端设备树或引脚复用 (pinmux) 配置。", flush=True)
        return 0
    finally:
        client.close()


def cmd_deploy(args):
    """上传并校验编译好的 drone-nano 到开发板。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    try:
        deploy_binary(client, persist=args.persist)
        return 0
    finally:
        client.close()


def cmd_stop(args):
    """向板端运行中的 drone-nano 发送 SIGTERM，安全关停测距并释放文件锁。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    client = open_ssh_client(host, port, user, args.password)
    try:
        stop_cmd = (
            "pids=$(ps | awk '/[d]rone-nano/ {print $1}'); "
            "if [ -z \"$pids\" ]; then echo '板端当前没有运行中的 drone-nano 进程。'; exit 0; fi; "
            "echo \"正在向进程 $pids 发送 SIGTERM 停机信号...\"; "
            "kill -TERM $pids 2>/dev/null || true; sleep 1; "
            "ps | grep '[d]rone-nano' || echo '采集进程已安全停止，文件锁已释放。'"
        )
        _, stdout, stderr = client.exec_command(stop_cmd, timeout=8)
        print(stdout.read().decode("utf-8", "replace").rstrip(), flush=True)
        err = stderr.read().decode("utf-8", "replace")
        if err.strip():
            print(err.rstrip(), file=sys.stderr, flush=True)
        return 0
    finally:
        client.close()


def cmd_run(args):
    """在板端启动 drone-nano 并实时监控诊断日志与传感器数据，按 Ctrl+C 安全停机。"""
    config = load_local_config()
    host, port, user = resolve_ssh_target(args, config)
    config = resolve_sensor_config(config)
    cli_args = sensor_arguments(config)

    client = open_ssh_client(host, port, user, args.password)
    channel = None
    remote_pid = None
    try:
        if args.deploy:
            deploy_binary(client, persist=args.persist)
        else:
            _, stdout, _ = client.exec_command(f"test -x {shlex.quote(REMOTE_BINARY)}", timeout=5)
            if stdout.channel.recv_exit_status() != 0:
                print("板端尚未部署可执行文件，正在自动上传...", flush=True)
                deploy_binary(client, persist=args.persist)

        remote_cmd = "echo DRONELAB_PID:$$; exec " + shlex.join([REMOTE_BINARY] + cli_args)
        print(f"启动实机采集：{shlex.join([REMOTE_BINARY] + cli_args)}", flush=True)
        print("按 Ctrl+C 可随时向 Nano 发送停机信号并安全关闭激光测距。\n", flush=True)

        channel = client.get_transport().open_session(timeout=8)
        channel.exec_command(remote_cmd)

        pending_out = b""
        pending_err = b""
        last_rx = time.monotonic()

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
                    if args.raw:
                        print(line.decode("utf-8", "replace"), flush=True)
                    else:
                        record = validate_record(json.loads(line))
                        print(format_record_summary(record), flush=True)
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
                    print(f"\n采集进程异常退出，退出码：{exit_code}（可对照 collector_def.h 状态码表排查）", file=sys.stderr, flush=True)
                return exit_code

            if time.monotonic() - last_rx > 15:
                raise RuntimeError("连续 15 秒未收到板端任何输出，请检查网络连接与传感器供电。")
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，正在通知 Nano 停止激光测距并退出...", flush=True)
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


def build_parser():
    """构造命令行子命令解析器。"""
    parser = argparse.ArgumentParser(description="LicheeRV Nano 编译清理、部署下载与实机调试工具")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("clean", help="清理 build/nano-riscv64 与 build/native 构建目录")

    for name, help_text in (
        ("inspect", "检查 Nano SSH 连接、架构与板端 /dev/i2c-* /dev/tty* 外设列表"),
        ("deploy", "将编译好的 drone-nano 上传到 Nano 并校验 SHA-256"),
        ("run", "在 Nano 上运行采集程序并实时监控诊断日志与测距/姿态数据"),
        ("stop", "停止板端后台运行的 drone-nano 进程并释放单实例锁"),
    ):
        item = sub.add_parser(name, help=help_text)
        item.add_argument("--host", help="覆盖 config/local.json 中的 Nano IP 地址")
        item.add_argument("--port", type=int, help="SSH 端口（默认 22）")
        item.add_argument("--user", help="SSH 用户名（默认 root）")
        item.add_argument("--password", help="SSH 密码（默认交互输入或读取 DRONE_NANO_PASSWORD）")
        if name in ("deploy", "run"):
            item.add_argument("--persist", action="store_true", help="同时备份一份到 /root/drone-nano")
        if name == "run":
            item.add_argument("--deploy", action="store_true", help="启动前先上传并校验最新编译产物")
            item.add_argument("--raw", action="store_true", help="直接打印原始 JSONL 而不转为中文摘要")

    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    dispatch = {
        "clean": cmd_clean,
        "inspect": cmd_inspect,
        "deploy": cmd_deploy,
        "run": cmd_run,
        "stop": cmd_stop,
    }
    try:
        return dispatch[args.command](args)
    except Exception as exc:
        print(f"错误：{exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())