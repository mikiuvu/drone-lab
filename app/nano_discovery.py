"""@file nano_discovery.py
@brief LicheeRV Nano 一键免密配对、开机 UDP 信标部署与 USB / 局域网多通道自动发现。
@note 发现通道按优先级融合：
      1. UDP 42100 局域网广播/定向单播（板端静态 C11 守护进程 drone-beacon，毫秒级返回 IP/主机名/机号/MAC）；
      2. 本机 USB 虚拟网卡（RNDIS / CDC-NCM）与 Sipeed MAC 前缀（48:da:35:）自动识别任意新板 10.x.y.1；
      3. 未配对与已配对开发板 mDNS（licheervnano.local 及 _ssh._tcp.local）解析（板端原生 avahi-daemon）；
      4. 本机 ARP 邻居表 MAC 匹配与候选地址 SSH 主机公钥指纹核验。
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import re
import select
import shlex
import socket
import struct
import subprocess
import threading
import time

import paramiko

from .nano_auth import (
    compute_host_key_fingerprint,
    connect_nano_ssh,
    ensure_local_ed25519_keypair,
    find_paired_board,
    get_client_server_fingerprint,
    host_entry_name,
    install_authorized_key,
    is_paired_fingerprint,
    is_trusted_fingerprint,
    load_paired_boards,
    normalize_mac,
    record_known_host_key,
    upsert_paired_board,
)
from .nano_wifi import query_wifi_status


DEFAULT_BEACON_PORT = 42100
MDNS_GROUP = "224.0.0.251"
MDNS_PORT = 5353
PROBE_PAYLOAD = b"DRONELAB_DISCOVER v1\n"
BEACON_BINARY_REL = Path("build") / "nano-riscv64" / "drone-beacon"
REMOTE_BEACON_BINARY = "/usr/local/bin/drone-beacon"
REMOTE_BEACON_CONF = "/etc/drone-lab/beacon.conf"
REMOTE_BEACON_INIT = "/etc/init.d/S95drone-beacon"

KNOWN_DEDICATED_IPS = ("192.168.42.1", "10.132.85.1", "10.132.86.1")
SIPEED_USB_MAC_PREFIXES = ("48:da:35:6e:", "48:da:35:6f:")
SIPEED_MAC_PREFIXES = ("48:da:35:",)
DEFAULT_MDNS_HOSTNAMES = ("licheervnano",)
NANO_HOSTNAME_HINTS = ("lichee", "nano", "sipeed")
_USB_NIC_INCLUDE_HINTS = (
    "rndis",
    "remote ndis",
    "usbncm",
    "cdc ncm",
    "ncm",
    "usb ethernet",
    "sipeed",
    "lichee",
    "gadget",
    "远程 ndis",
    "usb 以太网",
    "usb 网络",
)
_USB_NIC_EXCLUDE_HINTS = (
    "vmware",
    "virtualbox",
    "vbox",
    "hyper-v",
    "wsl",
    "tailscale",
    "zerotier",
    "wireguard",
    "wintun",
    "tap-",
    "vpn",
    "loopback",
    "bluetooth",
    "蓝牙",
    "wi-fi",
    "wifi",
    "wlan",
    "wireless",
    "无线",
    "802.11",
)

BEACON_INIT_SCRIPT = """#!/bin/sh
# Drone Lab LAN UDP discovery beacon service

DAEMON=/usr/local/bin/drone-beacon
CONF=/etc/drone-lab/beacon.conf
PIDFILE=/var/run/drone-beacon.pid
PORT=42100

[ -x "$DAEMON" ] || exit 0

case "$1" in
    start)
        if pidof drone-beacon >/dev/null 2>&1; then
            exit 0
        fi
        if command -v start-stop-daemon >/dev/null 2>&1; then
            start-stop-daemon -S -q -b -m -p "$PIDFILE" -x "$DAEMON" -- --port "$PORT" --conf "$CONF"
        else
            nohup "$DAEMON" --port "$PORT" --conf "$CONF" >/dev/null 2>&1 &
            echo $! > "$PIDFILE"
        fi
        ;;
    stop)
        if command -v start-stop-daemon >/dev/null 2>&1; then
            start-stop-daemon -K -q -p "$PIDFILE" -x "$DAEMON" 2>/dev/null || killall -TERM drone-beacon 2>/dev/null || true
        else
            killall -TERM drone-beacon 2>/dev/null || true
        fi
        rm -f "$PIDFILE"
        ;;
    restart|reload)
        "$0" stop
        sleep 0.15
        "$0" start
        ;;
    status)
        if pidof drone-beacon >/dev/null 2>&1; then
            echo "running"
            exit 0
        fi
        echo "stopped"
        exit 1
        ;;
    *)
        echo "Usage: $0 {start|stop|restart|status}" >&2
        exit 1
        ;;
esac
exit 0
"""


def is_sipeed_usb_mac(mac: str | None) -> bool:
    """判断 MAC 是否属于 LicheeRV Nano 官方镜像生成的 USB 虚拟网卡前缀（NCM 48:da:35:6e / RNDIS 48:da:35:6f）。"""
    norm = normalize_mac(mac or "")
    return bool(norm) and norm.startswith(SIPEED_USB_MAC_PREFIXES)


def is_sipeed_mac(mac: str | None) -> bool:
    """判断 MAC 是否属于 Sipeed / LicheeRV Nano 常用前缀。"""
    norm = normalize_mac(mac or "")
    return bool(norm) and norm.startswith(SIPEED_MAC_PREFIXES)


def _is_nano_hostname(hostname: str | None) -> bool:
    clean = (hostname or "").strip().lower()
    return bool(clean) and any(token in clean for token in NANO_HOSTNAME_HINTS)


def is_usb_ip(ip: str | None, usb_ips: set[str] | None = None) -> bool:
    """判断 IPv4 地址是否属于 LicheeRV Nano 的有线 USB 虚拟网卡网段（CDC-NCM / RNDIS）。"""
    clean = (ip or "").strip()
    if usb_ips and clean in usb_ips:
        return True
    return clean.startswith(("10.132.85.", "10.132.86."))


def format_discovered_board_label(item: dict) -> str:
    """生成适合下拉框和终端展示的单行开发板状态摘要。"""
    ip = str(item.get("ip") or "").strip()
    usb_flag = (
        bool(item.get("is_usb"))
        or is_usb_ip(ip)
        or (bool(item.get("usb_ip")) and item.get("usb_ip") == ip and not item.get("wlan_ip"))
    )
    link_tag = "[USB]" if usb_flag else "[无线]"
    vid = item.get("vehicle_id")
    veh_tag = f"机号 #{vid}" if vid is not None else "机号未设"
    hostname = str(item.get("hostname") or "").strip() or "licheervnano"
    auth_tag = "免密已配对" if item.get("paired") else "待配对"
    extra = []
    wlan_ip = str(item.get("wlan_ip") or "").strip()
    if usb_flag and wlan_ip and wlan_ip != ip:
        extra.append(f"wlan0={wlan_ip}")
    if item.get("onboard_running"):
        extra.append("主控运行中")
    via = str(item.get("via") or "").strip()
    if via:
        extra.append(via)
    tail = f" · {' / '.join(extra)}" if extra else ""
    return f"{link_tag} {veh_tag} · {hostname} · {ip} ({auth_tag}{tail})"


def read_board_primary_mac(client: paramiko.SSHClient) -> str:
    """读取板端主网卡 MAC 地址（优先 wlan0，回退 eth0/usb1/usb0）。"""
    cmd = (
        "for dev in wlan0 eth0 usb1 usb0; do "
        "  if [ -r /sys/class/net/$dev/address ]; then "
        "    val=$(cat /sys/class/net/$dev/address 2>/dev/null | tr 'A-Z' 'a-z'); "
        "    if [ -n \"$val\" ] && [ \"$val\" != '00:00:00:00:00:00' ]; then echo \"$val\"; break; fi; "
        "  fi; "
        "done"
    )
    _, out, _ = client.exec_command(cmd, timeout=6)
    return normalize_mac(out.read().decode("utf-8", "replace").strip())


def install_beacon_service(
    client: paramiko.SSHClient,
    root: str | Path,
    *,
    vehicle_id: int = 0,
    ssh_port: int = 22,
    ssh_user: str = "root",
    beacon_port: int = DEFAULT_BEACON_PORT,
) -> dict:
    """向板端部署静态编译的 drone-beacon 并注册 /etc/init.d/S95drone-beacon 开机自启守护服务。"""
    local_bin = Path(root) / BEACON_BINARY_REL
    if not local_bin.is_file():
        return {"installed": False, "running": False, "reason": f"缺少编译产物 {local_bin}"}

    _, arch_out, _ = client.exec_command("uname -m", timeout=6)
    arch = arch_out.read().decode("utf-8", "replace").strip()
    if arch != "riscv64":
        return {"installed": False, "running": False, "reason": f"目标架构 {arch} 非 riscv64"}

    raw_bytes = local_bin.read_bytes()
    expected_sha = hashlib.sha256(raw_bytes).hexdigest()

    _, sum_out, _ = client.exec_command(f"sha256sum {shlex.quote(REMOTE_BEACON_BINARY)} 2>/dev/null || true", timeout=6)
    remote_tokens = sum_out.read().decode("utf-8", "replace").split()
    need_upload = not (remote_tokens and remote_tokens[0] == expected_sha)

    _, mk_out, mk_err = client.exec_command("mkdir -p /usr/local/bin /etc/drone-lab /etc/init.d", timeout=6)
    if mk_out.channel.recv_exit_status() != 0:
        raise RuntimeError(mk_err.read().decode("utf-8", "replace").strip() or "创建板端服务目录失败")

    conf_text = (
        f"VEHICLE_ID={int(vehicle_id)}\n"
        f"SSH_PORT={int(ssh_port)}\n"
        f"SSH_USER={(ssh_user or 'root').strip() or 'root'}\n"
    )
    init_text = BEACON_INIT_SCRIPT.replace("PORT=42100", f"PORT={int(beacon_port)}").replace("\r\n", "\n")

    with client.open_sftp() as sftp:
        sftp.get_channel().settimeout(15)
        if need_upload:
            tmp_bin = f"{REMOTE_BEACON_BINARY}.new"
            sftp.put(str(local_bin), tmp_bin)
            sftp.chmod(tmp_bin, 0o755)
        with sftp.open(f"{REMOTE_BEACON_CONF}.new", "wb") as handle:
            handle.write(conf_text.encode("utf-8"))
        try:
            sftp.chmod(f"{REMOTE_BEACON_CONF}.new", 0o644)
        except OSError:
            pass
        with sftp.open(f"{REMOTE_BEACON_INIT}.new", "wb") as handle:
            handle.write(init_text.encode("utf-8"))
        try:
            sftp.chmod(f"{REMOTE_BEACON_INIT}.new", 0o755)
        except OSError:
            pass

    activate_cmds = []
    if need_upload:
        activate_cmds.append(f"mv {REMOTE_BEACON_BINARY}.new {REMOTE_BEACON_BINARY}")
    activate_cmds.extend(
        [
            f"mv {REMOTE_BEACON_CONF}.new {REMOTE_BEACON_CONF}",
            f"mv {REMOTE_BEACON_INIT}.new {REMOTE_BEACON_INIT}",
            f"chmod 755 {REMOTE_BEACON_BINARY} {REMOTE_BEACON_INIT}",
            f"sha256sum {REMOTE_BEACON_BINARY}",
        ]
    )
    _, act_out, act_err = client.exec_command(" && ".join(activate_cmds), timeout=8)
    if act_out.channel.recv_exit_status() != 0:
        raise RuntimeError(act_err.read().decode("utf-8", "replace").strip() or "部署 drone-beacon 失败")
    verify_tokens = act_out.read().decode("utf-8", "replace").split()
    if not verify_tokens or verify_tokens[0] != expected_sha:
        raise RuntimeError("drone-beacon 上传后 SHA-256 校验不一致")

    _, st_out, _ = client.exec_command(
        f"{REMOTE_BEACON_INIT} restart && sync && {REMOTE_BEACON_INIT} status",
        timeout=8,
    )
    status_word = st_out.read().decode("utf-8", "replace").strip()
    running = "running" in status_word
    return {"installed": True, "running": running, "uploaded": need_upload}


def pair_nano_board(
    client: paramiko.SSHClient,
    root: str | Path,
    *,
    host: str,
    port: int = 22,
    user: str = "root",
    vehicle_id: int = 0,
    install_beacon: bool = True,
    verify_key_login: bool = True,
) -> dict:
    """执行一键免密配对：写入本机 Ed25519 公钥、登记开发板主机指纹与机号、部署开机发现信标并自检免密连接。"""
    root_path = Path(root)
    clean_host = (host or "").strip()
    port_num = int(port or 22)
    clean_user = (user or "root").strip() or "root"
    veh_num = int(vehicle_id or 0)

    _, pub_path, pub_line = ensure_local_ed25519_keypair(root_path)
    auth_file = install_authorized_key(client, pub_line)

    wifi = query_wifi_status(client)
    hostname = wifi.get("hostname") or ""
    if not hostname:
        _, h_out, _ = client.exec_command("hostname 2>/dev/null || true", timeout=5)
        hostname = h_out.read().decode("utf-8", "replace").strip()
    mac = read_board_primary_mac(client)
    wlan_ip = (wifi.get("wlan_ip") or "").strip()

    srv_key, fp = get_client_server_fingerprint(client)
    paired_entry = None
    if srv_key is not None and fp:
        record_known_host_key(
            root_path,
            host_entry_name(clean_host, port_num),
            srv_key,
            client=client,
            raw_ip=clean_host,
        )
        if wlan_ip and wlan_ip != clean_host:
            record_known_host_key(
                root_path,
                host_entry_name(wlan_ip, port_num),
                srv_key,
                raw_ip=wlan_ip,
            )
        preferred_ip = wlan_ip if wlan_ip else clean_host
        paired_entry = upsert_paired_board(
            root_path,
            fingerprint=fp,
            key_type=srv_key.get_name(),
            key_base64=srv_key.get_base64(),
            hostname=hostname,
            vehicle_id=veh_num,
            mac=mac,
            last_ip=preferred_ip,
            ssh_port=port_num,
            ssh_user=clean_user,
        )

    beacon_info = {"installed": False, "running": False}
    if install_beacon:
        beacon_info = install_beacon_service(
            client,
            root_path,
            vehicle_id=veh_num,
            ssh_port=port_num,
            ssh_user=clean_user,
        )

    key_verified = False
    if verify_key_login:
        verify_client = connect_nano_ssh(
            root_path,
            clean_host,
            port=port_num,
            user=clean_user,
            key_only=True,
            timeout=5.0,
            auth_timeout=6.0,
            banner_timeout=6.0,
        )
        try:
            _, v_out, _ = verify_client.exec_command("echo ok", timeout=4)
            key_verified = v_out.read().decode("utf-8", "replace").strip() == "ok"
        finally:
            verify_client.close()

    return {
        "host": clean_host,
        "port": port_num,
        "user": clean_user,
        "hostname": hostname,
        "vehicle_id": veh_num,
        "mac": mac,
        "wlan_ip": wlan_ip,
        "wifi": wifi,
        "fingerprint": fp,
        "authorized_keys": auth_file,
        "public_key_path": str(pub_path),
        "paired_board": paired_entry,
        "beacon": beacon_info,
        "key_verified": key_verified,
    }


def _is_usable_unicast_ipv4(ip_str: str) -> bool:
    try:
        addr = ipaddress.IPv4Address(ip_str)
    except ValueError:
        return False
    if addr.is_loopback or addr.is_multicast or addr.is_unspecified:
        return False
    if ip_str == "255.255.255.255" or ip_str.endswith(".255"):
        return False
    return True


def parse_arp_table(raw_text: str) -> tuple[list[tuple[str, str]], list[tuple[str, str]]]:
    """解析 Windows / Linux 的 `arp -a` 输出，提取 (本机接口IP, 子网广播IP) 与 (邻居IP, 归一化MAC)。"""
    iface_bcasts: list[tuple[str, str]] = []
    neighbors: list[tuple[str, str]] = []
    seen_ifaces: set[tuple[str, str]] = set()
    seen_neighbors: set[str] = set()

    current_iface = ""
    for line in (raw_text or "").splitlines():
        iface_match = re.search(r"(\d{1,3}(?:\.\d{1,3}){3})\s+---\s+0x[0-9a-fA-F]+", line)
        if iface_match:
            current_iface = iface_match.group(1)
            continue

        ip_match = re.search(r"(\d{1,3}(?:\.\d{1,3}){3})", line)
        mac_match = re.search(r"([0-9a-fA-F]{1,2}(?:[:-][0-9a-fA-F]{1,2}){5})", line)
        if not ip_match or not mac_match:
            continue
        ip_str = ip_match.group(1)
        raw_mac = mac_match.group(1).lower().replace("-", ":")
        if raw_mac == "ff:ff:ff:ff:ff:ff":
            if current_iface and ip_str != "255.255.255.255":
                pair = (current_iface, ip_str)
                if pair not in seen_ifaces:
                    seen_ifaces.add(pair)
                    iface_bcasts.append(pair)
            continue

        norm_mac = normalize_mac(raw_mac)
        if not norm_mac or not _is_usable_unicast_ipv4(ip_str):
            continue
        if ip_str not in seen_neighbors:
            seen_neighbors.add(ip_str)
            neighbors.append((ip_str, norm_mac))

    return iface_bcasts, neighbors


def read_system_arp_table() -> tuple[list[tuple[str, str]], list[tuple[str, str]]]:
    """读取操作系统当前 ARP 邻居表；命令不可用时静默返回空列表。"""
    kwargs = {"capture_output": True, "timeout": 1.5, "check": False}
    if hasattr(subprocess, "CREATE_NO_WINDOW"):
        kwargs["creationflags"] = subprocess.CREATE_NO_WINDOW
    try:
        proc = subprocess.run(["arp", "-a"], **kwargs)
        raw = proc.stdout.decode("utf-8", "ignore")
    except Exception:
        return [], []
    return parse_arp_table(raw)


def _first_ipv4(text: str) -> str:
    match = re.search(r"(\d{1,3}(?:\.\d{1,3}){3})", text or "")
    return match.group(1) if match else ""


def parse_ipconfig_usb_candidates(raw_text: str) -> tuple[list[tuple[str, str]], list[dict]]:
    """解析 Windows `ipconfig /all` 输出（支持中英文），提取本地接口广播及 USB 虚拟网卡候选开发板 IP。"""
    iface_bcasts: list[tuple[str, str]] = []
    seen_bcasts: set[tuple[str, str]] = set()
    usb_candidates: list[dict] = []
    seen_usb_ips: set[str] = set()

    sections: list[tuple[str, list[str]]] = []
    current_header = ""
    current_lines: list[str] = []
    for raw_line in (raw_text or "").splitlines():
        line = raw_line.rstrip()
        if not line:
            continue
        if not raw_line[0].isspace() and (line.endswith(":") or line.endswith("：")):
            if current_header:
                sections.append((current_header, current_lines))
            current_header = line.rstrip(":：").strip()
            current_lines = []
        elif current_header:
            current_lines.append(line)
    if current_header:
        sections.append((current_header, current_lines))

    for header, lines in sections:
        description = ""
        disconnected = False
        ipv4 = ""
        netmask = ""
        dhcp_server = ""
        gateway = ""
        pending_field = ""

        for line in lines:
            if ":" in line or "：" in line:
                sep = ":" if ":" in line else "："
                key_raw, val_raw = line.split(sep, 1)
                key = re.sub(r"[.\s]+", " ", key_raw).strip().lower()
                val = val_raw.strip()
                pending_field = ""
                if key in ("description", "描述"):
                    description = val
                elif key in ("media state", "媒体状态"):
                    if "disconnected" in val.lower() or "已断开" in val or "断开连接" in val:
                        disconnected = True
                elif "ipv4" in key and not ipv4:
                    cand = _first_ipv4(val)
                    if _is_usable_unicast_ipv4(cand):
                        ipv4 = cand
                elif key in ("subnet mask", "子网掩码") and not netmask:
                    netmask = _first_ipv4(val)
                elif key in ("dhcp server", "dhcp 服务器") and not dhcp_server:
                    cand = _first_ipv4(val)
                    if _is_usable_unicast_ipv4(cand):
                        dhcp_server = cand
                elif key in ("default gateway", "默认网关"):
                    pending_field = "gateway"
                    cand = _first_ipv4(val)
                    if _is_usable_unicast_ipv4(cand) and not gateway:
                        gateway = cand
            elif pending_field == "gateway" and not gateway:
                cand = _first_ipv4(line)
                if _is_usable_unicast_ipv4(cand):
                    gateway = cand

        if disconnected or not ipv4:
            continue
        try:
            iface = ipaddress.IPv4Interface(f"{ipv4}/{netmask or '255.255.255.0'}")
        except ValueError:
            continue
        if iface.network.prefixlen < 31:
            bcast = str(iface.network.broadcast_address)
            pair = (ipv4, bcast)
            if pair not in seen_bcasts:
                seen_bcasts.add(pair)
                iface_bcasts.append(pair)
        else:
            bcast = ""

        haystack = f"{header} {description}".lower()
        if any(bad in haystack for bad in _USB_NIC_EXCLUDE_HINTS):
            continue
        if not any(good in haystack for good in _USB_NIC_INCLUDE_HINTS):
            continue

        candidate_ips: list[str] = []
        for ip_cand in (dhcp_server, gateway):
            if ip_cand and ip_cand != ipv4 and _is_usable_unicast_ipv4(ip_cand) and ip_cand not in candidate_ips:
                candidate_ips.append(ip_cand)
        if iface.network.prefixlen == 24:
            first_host = str(iface.network.network_address + 1)
            if first_host != ipv4 and _is_usable_unicast_ipv4(first_host) and first_host not in candidate_ips:
                candidate_ips.append(first_host)

        for cand_ip in candidate_ips:
            if cand_ip in seen_usb_ips:
                continue
            seen_usb_ips.add(cand_ip)
            usb_candidates.append(
                {
                    "ip": cand_ip,
                    "local_ip": ipv4,
                    "broadcast": bcast,
                    "description": description or header,
                    "via": "USB网卡",
                }
            )

    return iface_bcasts, usb_candidates


def read_windows_usb_nic_candidates() -> tuple[list[tuple[str, str]], list[dict]]:
    """在 Windows 上通过 `ipconfig /all` 读取活跃 USB 虚拟网卡（RNDIS / NCM）及候选板端 IP。"""
    if os.name != "nt":
        return [], []
    kwargs = {"capture_output": True, "timeout": 2.0, "check": False}
    if hasattr(subprocess, "CREATE_NO_WINDOW"):
        kwargs["creationflags"] = subprocess.CREATE_NO_WINDOW
    try:
        proc = subprocess.run(["ipconfig", "/all"], **kwargs)
        raw_bytes = proc.stdout or b""
        try:
            raw_text = raw_bytes.decode("mbcs")
        except Exception:
            raw_text = raw_bytes.decode("utf-8", "ignore")
    except Exception:
        return [], []
    return parse_ipconfig_usb_candidates(raw_text)


def _encode_dns_name(name: str) -> bytes:
    parts = [part for part in (name or "").strip().strip(".").split(".") if part]
    out = bytearray()
    for part in parts:
        encoded = part.encode("utf-8")
        if not encoded or len(encoded) > 63:
            raise ValueError(f"非法 DNS 标签：{part}")
        out.append(len(encoded))
        out.extend(encoded)
    out.append(0)
    return bytes(out)


def _decode_dns_name(packet: bytes, offset: int) -> tuple[str, int]:
    labels: list[str] = []
    visited: set[int] = set()
    jumped = False
    next_offset = offset
    length_total = len(packet)

    while offset < length_total:
        token = packet[offset]
        if token == 0:
            if not jumped:
                next_offset = offset + 1
            return ".".join(labels), next_offset
        if (token & 0xC0) == 0xC0:
            if offset + 1 >= length_total:
                raise ValueError("DNS 压缩指针截断")
            ptr = ((token & 0x3F) << 8) | packet[offset + 1]
            if ptr >= length_total or ptr in visited:
                raise ValueError("DNS 压缩指针越界或循环")
            visited.add(ptr)
            if not jumped:
                next_offset = offset + 2
                jumped = True
            offset = ptr
            continue
        if (token & 0xC0) != 0:
            raise ValueError("不支持的 DNS 标签类型")
        end = offset + 1 + token
        if end > length_total:
            raise ValueError("DNS 标签长度越界")
        labels.append(packet[offset + 1 : end].decode("utf-8", "replace"))
        offset = end
        if not jumped:
            next_offset = offset

    raise ValueError("DNS 域名缺少结束符")


def build_mdns_query(questions: list[tuple[str, int]], *, unicast_response: bool = True) -> bytes:
    """构造标准 RFC 6762 mDNS 查询报文（支持 PTR=12 与 A=1，默认请求 QU 单播回复）。"""
    qclass = 0x8001 if unicast_response else 0x0001
    header = struct.pack("!HHHHHH", 0, 0, len(questions), 0, 0, 0)
    body = bytearray(header)
    for qname, qtype in questions:
        body.extend(_encode_dns_name(qname))
        body.extend(struct.pack("!HH", int(qtype), qclass))
    return bytes(body)


def parse_mdns_response(packet: bytes) -> dict:
    """解析 mDNS 响应报文中的 PTR、SRV 与 A 记录；畸形报文返回空结构。"""
    empty = {"ptrs": [], "srvs": {}, "a_records": {}}
    if not packet or len(packet) < 12:
        return empty
    try:
        _txid, flags, qdcount, ancount, nscount, arcount = struct.unpack("!HHHHHH", packet[:12])
        if (flags & 0x8000) == 0:
            return empty
        offset = 12
        for _ in range(qdcount):
            _, offset = _decode_dns_name(packet, offset)
            offset += 4
            if offset > len(packet):
                return empty

        ptrs: list[tuple[str, str]] = []
        srvs: dict[str, tuple[int, str]] = {}
        a_records: dict[str, list[str]] = {}

        for _ in range(ancount + nscount + arcount):
            if offset >= len(packet):
                break
            rr_name, offset = _decode_dns_name(packet, offset)
            if offset + 10 > len(packet):
                break
            rtype, _rclass, ttl, rdlength = struct.unpack("!HHIH", packet[offset : offset + 10])
            rdata_start = offset + 10
            offset = rdata_start + rdlength
            if offset > len(packet):
                break
            if ttl == 0:
                continue
            rr_key = rr_name.strip(".").lower()
            if rtype == 1 and rdlength == 4:
                ip_str = socket.inet_ntoa(packet[rdata_start : rdata_start + 4])
                if _is_usable_unicast_ipv4(ip_str):
                    bucket = a_records.setdefault(rr_key, [])
                    if ip_str not in bucket:
                        bucket.append(ip_str)
            elif rtype == 12:
                target, _ = _decode_dns_name(packet, rdata_start)
                clean_target = target.strip(".")
                if clean_target:
                    ptrs.append((rr_key, clean_target))
            elif rtype == 33 and rdlength >= 6:
                _prio, _weight, port = struct.unpack("!HHH", packet[rdata_start : rdata_start + 6])
                target, _ = _decode_dns_name(packet, rdata_start + 6)
                clean_target = target.strip(".")
                if clean_target and port > 0:
                    srvs[rr_key] = (int(port), clean_target)
        return {"ptrs": ptrs, "srvs": srvs, "a_records": a_records}
    except Exception:
        return empty


def _short_mdns_hostname(fqdn: str) -> str:
    clean = (fqdn or "").strip().rstrip(".")
    if clean.lower().endswith(".local"):
        return clean[:-6]
    return clean


def _probe_mdns_services(
    iface_bcasts: list[tuple[str, str]],
    hostnames: list[str],
    *,
    wait_s: float = 0.45,
) -> list[dict]:
    """通过组播 mDNS 查询 `_ssh._tcp.local` 与指定 `<host>.local` 的 A 记录，兼容未配对新板子。"""
    normalized_hosts: list[str] = []
    for h in hostnames:
        short = _short_mdns_hostname(h)
        if short and short.lower() not in {x.lower() for x in normalized_hosts}:
            normalized_hosts.append(short)

    questions: list[tuple[str, int]] = [("_ssh._tcp.local", 12)]
    for short in normalized_hosts:
        questions.append((f"{short}.local", 1))
    query_pkt = build_mdns_query(questions, unicast_response=True)

    sockets: list[socket.socket] = []
    bound_locals: set[str] = set()
    for local_ip, _ in iface_bcasts:
        if not local_ip or local_ip in bound_locals:
            continue
        bound_locals.add(local_ip)
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(local_ip))
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
            sock.setblocking(False)
            sock.bind((local_ip, 0))
            sockets.append(sock)
        except OSError:
            pass
    if not sockets:
        try:
            wild = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            wild.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
            wild.setblocking(False)
            wild.bind(("0.0.0.0", 0))
            sockets.append(wild)
        except OSError:
            return []

    def _broadcast(pkt: bytes):
        for sock in sockets:
            try:
                sock.sendto(pkt, (MDNS_GROUP, MDNS_PORT))
            except OSError:
                pass

    all_ptrs: list[tuple[str, str]] = []
    all_srvs: dict[str, tuple[int, str]] = {}
    all_a: dict[str, list[str]] = {}
    followup_queried: set[str] = set()

    try:
        _broadcast(query_pkt)
        second_at = time.monotonic() + min(0.14, wait_s * 0.4)
        second_sent = False
        deadline = time.monotonic() + max(0.12, wait_s)

        while True:
            now = time.monotonic()
            if not second_sent and now >= second_at:
                _broadcast(query_pkt)
                second_sent = True
            remaining = deadline - now
            if remaining <= 0:
                break
            ready, _, _ = select.select(sockets, [], [], min(0.06, remaining))
            for r_sock in ready:
                while True:
                    try:
                        data, _peer = r_sock.recvfrom(4096)
                    except BlockingIOError:
                        break
                    except OSError:
                        break
                    parsed = parse_mdns_response(data)
                    for svc, inst in parsed["ptrs"]:
                        if (svc, inst) not in all_ptrs:
                            all_ptrs.append((svc, inst))
                    all_srvs.update(parsed["srvs"])
                    for host_k, ips in parsed["a_records"].items():
                        bucket = all_a.setdefault(host_k, [])
                        for ip_str in ips:
                            if ip_str not in bucket:
                                bucket.append(ip_str)
                    extra_q: list[tuple[str, int]] = []
                    for svc, inst in parsed["ptrs"]:
                        if svc == "_ssh._tcp.local":
                            inst_k = inst.lower()
                            if inst_k not in all_srvs and inst_k not in followup_queried:
                                followup_queried.add(inst_k)
                                extra_q.append((inst, 33))
                    for _inst_k, (_p, tgt) in parsed["srvs"].items():
                        tgt_k = tgt.lower()
                        if tgt_k not in all_a and tgt_k not in followup_queried:
                            followup_queried.add(tgt_k)
                            extra_q.append((tgt, 1))
                    if extra_q:
                        _broadcast(build_mdns_query(extra_q, unicast_response=True))
    finally:
        for sock in sockets:
            try:
                sock.close()
            except OSError:
                pass

    discovered: list[dict] = []
    seen_keys: set[tuple[str, int]] = set()

    for svc, inst in all_ptrs:
        if svc != "_ssh._tcp.local":
            continue
        srv = all_srvs.get(inst.lower())
        if not srv:
            continue
        port, target = srv
        short_host = _short_mdns_hostname(target)
        for ip_str in all_a.get(target.lower(), []):
            key = (ip_str, port)
            if key in seen_keys:
                continue
            seen_keys.add(key)
            discovered.append(
                {
                    "ip": ip_str,
                    "port": port,
                    "hostname": short_host,
                    "instance": inst,
                    "via": "mDNS",
                }
            )

    for short in normalized_hosts:
        fqdn_key = f"{short}.local".lower()
        for ip_str in all_a.get(fqdn_key, []):
            key = (ip_str, 22)
            if key in seen_keys:
                continue
            seen_keys.add(key)
            discovered.append(
                {
                    "ip": ip_str,
                    "port": 22,
                    "hostname": short,
                    "instance": "",
                    "via": "mDNS",
                }
            )

    return discovered


def _resolve_mdns_hosts_bounded(hostnames: list[tuple[str, int]], timeout_s: float) -> list[tuple[str, int, str]]:
    """在严格时间上限内调用系统 mDNS 解析，避免未插板时阻塞扫描。"""
    if not hostnames or timeout_s <= 0:
        return []
    results: list[tuple[str, int, str]] = []
    lock = threading.Lock()
    threads: list[threading.Thread] = []

    def _worker(host: str, port: int):
        ips = _resolve_mdns_ipv4(host, port)
        if ips:
            with lock:
                for ip_str in ips:
                    results.append((ip_str, port, _short_mdns_hostname(host)))

    for host, port in hostnames:
        th = threading.Thread(target=_worker, args=(host, port), daemon=True)
        th.start()
        threads.append(th)

    deadline = time.monotonic() + max(0.05, timeout_s)
    for th in threads:
        rem = deadline - time.monotonic()
        if rem <= 0:
            break
        th.join(timeout=rem)

    with lock:
        return list(results)


def _probe_udp_beacons(
    iface_bcasts: list[tuple[str, str]],
    unicast_ips: list[str],
    *,
    beacon_port: int,
    wait_s: float,
) -> list[tuple[str, dict]]:
    """在所有本地 IPv4 网卡上发送 UDP 广播与定向单播探测包，收集板端 drone-beacon 响应。"""
    sockets: list[tuple[socket.socket, str]] = []
    try:
        wild = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        wild.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        wild.setblocking(False)
        wild.bind(("0.0.0.0", 0))
        sockets.append((wild, ""))
    except OSError:
        pass

    bound_locals: set[str] = set()
    for local_ip, _ in iface_bcasts:
        if local_ip in bound_locals:
            continue
        bound_locals.add(local_ip)
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.setblocking(False)
            sock.bind((local_ip, 0))
            sockets.append((sock, local_ip))
        except OSError:
            continue

    if not sockets:
        return []

    def _send_burst():
        for sock, local_ip in sockets:
            if not local_ip:
                for target_ip in ("255.255.255.255", *unicast_ips):
                    if not target_ip:
                        continue
                    try:
                        sock.sendto(PROBE_PAYLOAD, (target_ip, beacon_port))
                    except OSError:
                        pass
            else:
                for iface_ip, bcast_ip in iface_bcasts:
                    if iface_ip == local_ip:
                        try:
                            sock.sendto(PROBE_PAYLOAD, (bcast_ip, beacon_port))
                        except OSError:
                            pass
                try:
                    sock.sendto(PROBE_PAYLOAD, ("255.255.255.255", beacon_port))
                except OSError:
                    pass

    responses: list[tuple[str, dict]] = []
    seen_peer_ips: set[str] = set()
    sock_objs = [s for s, _ in sockets]

    try:
        _send_burst()
        second_burst_at = time.monotonic() + min(0.15, wait_s * 0.4)
        second_sent = False
        deadline = time.monotonic() + max(0.15, wait_s)

        while True:
            now = time.monotonic()
            if not second_sent and now >= second_burst_at:
                _send_burst()
                second_sent = True
            remaining = deadline - now
            if remaining <= 0:
                break
            ready, _, _ = select.select(sock_objs, [], [], min(0.08, remaining))
            for r_sock in ready:
                while True:
                    try:
                        data, peer = r_sock.recvfrom(2048)
                    except BlockingIOError:
                        break
                    except OSError:
                        break
                    peer_ip = peer[0]
                    try:
                        payload = json.loads(data.decode("utf-8", "replace").strip())
                    except ValueError:
                        continue
                    if not isinstance(payload, dict) or payload.get("type") != "drone_beacon":
                        continue
                    if peer_ip not in seen_peer_ips:
                        seen_peer_ips.add(peer_ip)
                        responses.append((peer_ip, payload))
                    reported_wlan = str(payload.get("wlan_ip") or "").strip()
                    if (
                        reported_wlan
                        and _is_usable_unicast_ipv4(reported_wlan)
                        and reported_wlan not in seen_peer_ips
                        and reported_wlan not in unicast_ips
                    ):
                        unicast_ips.append(reported_wlan)
                        try:
                            sock_objs[0].sendto(PROBE_PAYLOAD, (reported_wlan, beacon_port))
                        except OSError:
                            pass
    finally:
        for sock, _ in sockets:
            try:
                sock.close()
            except OSError:
                pass

    return responses


def _resolve_mdns_ipv4(hostname: str, port: int = 22) -> list[str]:
    clean = (hostname or "").strip().rstrip(".")
    if not clean:
        return []
    mdns_name = clean if clean.endswith(".local") else f"{clean}.local"
    try:
        infos = socket.getaddrinfo(mdns_name, port, socket.AF_INET, socket.SOCK_STREAM)
    except OSError:
        return []
    ips: list[str] = []
    for info in infos:
        ip_str = info[4][0]
        if _is_usable_unicast_ipv4(ip_str) and ip_str not in ips:
            ips.append(ip_str)
    return ips


def _probe_ssh_server_fingerprint(ip: str, port: int = 22, timeout_s: float = 0.75) -> str:
    """建立轻量 TCP + SSH 握手读取远端主机公钥 SHA256 指纹（不尝试登录认证）。"""
    sock = None
    transport = None
    try:
        sock = socket.create_connection((ip, int(port or 22)), timeout=timeout_s)
        transport = paramiko.Transport(sock)
        transport.banner_timeout = timeout_s
        transport.handshake_timeout = timeout_s
        transport.start_client(timeout=timeout_s)
        key = transport.get_remote_server_key()
        if key is None:
            return ""
        return compute_host_key_fingerprint(key)
    except Exception:
        return ""
    finally:
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass


def discover_nano_boards(
    root: str | Path,
    *,
    timeout_s: float = 1.2,
    beacon_port: int = DEFAULT_BEACON_PORT,
    extra_hosts: list[str] | None = None,
    enable_mdns: bool = True,
    enable_ssh_probe: bool = True,
    usb_only: bool = False,
) -> list[dict]:
    """自动扫描 USB 直连新板（10.x.y.1）、mDNS 与局域网中的在线 LicheeRV Nano 开发板。"""
    root_path = Path(root)
    paired_boards = load_paired_boards(root_path)
    local_cfg_file = root_path / "config" / "local.json"
    configured_host = ""
    configured_port = 22
    configured_user = "root"
    if local_cfg_file.is_file():
        try:
            ssh_cfg = json.loads(local_cfg_file.read_text(encoding="utf-8-sig")).get("ssh", {})
            configured_host = str(ssh_cfg.get("host") or "").strip()
            configured_port = int(ssh_cfg.get("port") or 22)
            configured_user = str(ssh_cfg.get("user") or "root").strip() or "root"
        except Exception:
            pass

    iface_bcasts, arp_neighbors = read_system_arp_table()
    win_iface_bcasts, usb_nic_candidates = read_windows_usb_nic_candidates()
    seen_bcasts = set(iface_bcasts)
    for pair in win_iface_bcasts:
        if pair not in seen_bcasts:
            seen_bcasts.add(pair)
            iface_bcasts.append(pair)

    arp_mac_by_ip = {ip: mac for ip, mac in arp_neighbors}
    detected_usb_ips: set[str] = set()
    for cand in usb_nic_candidates:
        detected_usb_ips.add(cand["ip"])
    for n_ip, n_mac in arp_neighbors:
        if is_sipeed_usb_mac(n_mac):
            detected_usb_ips.add(n_ip)

    unicast_seeds: list[str] = []
    seed_sources = (
        *(c["ip"] for c in usb_nic_candidates),
        *(extra_hosts or []),
    ) if usb_only else (
        *(c["ip"] for c in usb_nic_candidates),
        *(extra_hosts or []),
        configured_host,
        *(b.get("last_ip", "") for b in paired_boards),
        *KNOWN_DEDICATED_IPS,
    )
    for candidate in seed_sources:
        clean = (candidate or "").strip()
        if _is_usable_unicast_ipv4(clean) and clean not in unicast_seeds:
            unicast_seeds.append(clean)

    paired_macs = {b["mac"]: b for b in paired_boards if b.get("mac")}
    for n_ip, n_mac in arp_neighbors:
        if usb_only:
            if is_sipeed_usb_mac(n_mac) and n_ip not in unicast_seeds:
                unicast_seeds.append(n_ip)
        elif (n_mac in paired_macs or is_sipeed_mac(n_mac)) and n_ip not in unicast_seeds:
            unicast_seeds.append(n_ip)

    mdns_hosts: list[tuple[str, int, dict | None]] = []
    seen_mdns_hosts: set[tuple[str, int]] = set()
    if enable_mdns and not usb_only:
        for b in paired_boards:
            h = (b.get("hostname") or "").strip()
            p = int(b.get("ssh_port") or 22)
            if h and (h.lower(), p) not in seen_mdns_hosts:
                seen_mdns_hosts.add((h.lower(), p))
                mdns_hosts.append((h, p, b))
        for default_h in DEFAULT_MDNS_HOSTNAMES:
            if (default_h.lower(), 22) not in seen_mdns_hosts:
                seen_mdns_hosts.add((default_h.lower(), 22))
                mdns_hosts.append((default_h, 22, None))

    udp_budget = (
        min(max(0.2, float(timeout_s) * 0.55), 0.75)
        if (enable_mdns or enable_ssh_probe)
        else max(0.2, float(timeout_s))
    )
    mdns_budget = min(max(0.2, float(timeout_s) * 0.45), 0.55)
    beacon_hits: list[tuple[str, dict]] = []
    mdns_service_hits: list[dict] = []
    os_mdns_hits: list[tuple[str, int, str]] = []

    if not usb_only:
        with ThreadPoolExecutor(max_workers=3) as pool:
            f_udp = pool.submit(
                _probe_udp_beacons,
                iface_bcasts,
                list(unicast_seeds),
                beacon_port=beacon_port,
                wait_s=udp_budget,
            )
            f_mdns_svc = (
                pool.submit(
                    _probe_mdns_services,
                    iface_bcasts,
                    [h for h, _, _ in mdns_hosts],
                    wait_s=mdns_budget,
                )
                if enable_mdns
                else None
            )
            f_mdns_os = (
                pool.submit(
                    _resolve_mdns_hosts_bounded,
                    [(h, p) for h, p, _ in mdns_hosts],
                    mdns_budget,
                )
                if enable_mdns
                else None
            )
            beacon_hits = f_udp.result()
            if f_mdns_svc is not None:
                mdns_service_hits = f_mdns_svc.result()
            if f_mdns_os is not None:
                os_mdns_hits = f_mdns_os.result()
    elif enable_mdns:
        usb_ifaces = [
            (c["local_ip"], c["broadcast"])
            for c in usb_nic_candidates
            if c.get("local_ip") and c.get("broadcast")
        ]
        if usb_ifaces:
            mdns_service_hits = _probe_mdns_services(
                usb_ifaces,
                list(DEFAULT_MDNS_HOSTNAMES),
                wait_s=min(0.45, max(0.2, float(timeout_s) * 0.4)),
            )

    discovered_by_endpoint: dict[tuple[str, int], dict] = {}
    for peer_ip, payload in beacon_hits:
        ssh_port = int(payload.get("ssh_port") or 22)
        ssh_user = str(payload.get("ssh_user") or "root").strip() or "root"
        mac = normalize_mac(str(payload.get("mac") or "")) or arp_mac_by_ip.get(peer_ip, "")
        hostname = str(payload.get("hostname") or "").strip()
        vid_raw = payload.get("vehicle")
        vid = int(vid_raw) if isinstance(vid_raw, int) and not isinstance(vid_raw, bool) else None
        matched_pair = find_paired_board(root_path, mac=mac, hostname=hostname, ip=peer_ip)
        fp = matched_pair["fingerprint"] if matched_pair else ""
        is_paired = bool(matched_pair and is_paired_fingerprint(root_path, fp))
        if vid is None and matched_pair and matched_pair.get("vehicle_id") is not None:
            vid = matched_pair["vehicle_id"]
        reported_usb = str(payload.get("usb_ip") or "").strip()
        if reported_usb and _is_usable_unicast_ipv4(reported_usb):
            detected_usb_ips.add(reported_usb)
        peer_is_usb = is_usb_ip(peer_ip, detected_usb_ips) or (bool(reported_usb) and peer_ip == reported_usb)
        entry = {
            "ip": peer_ip,
            "wlan_ip": str(payload.get("wlan_ip") or "").strip(),
            "usb_ip": reported_usb or (peer_ip if peer_is_usb else ""),
            "is_usb": peer_is_usb,
            "hostname": hostname or (matched_pair.get("hostname", "") if matched_pair else ""),
            "vehicle_id": vid,
            "mac": mac,
            "ssh_port": ssh_port,
            "ssh_user": ssh_user,
            "paired": is_paired,
            "fingerprint": fp,
            "onboard_running": bool(payload.get("onboard_running")),
            "via": "UDP信标",
        }
        entry["display_label"] = format_discovered_board_label(entry)
        discovered_by_endpoint[(peer_ip, ssh_port)] = entry

    # 对尚未通过 UDP 信标响应的候选地址（USB 网卡 / Sipeed MAC / mDNS / ARP / 历史 IP / 专用网段），并发探测 SSH 主机指纹
    probe_candidates: dict[tuple[str, int], dict] = {}

    def _add_candidate(
        ip_str: str,
        port_num: int,
        user_str: str,
        via_tag: str,
        paired_hint: dict | None = None,
        trusted_subnet: bool = False,
        hostname_hint: str = "",
        is_usb_hint: bool = False,
    ):
        if not _is_usable_unicast_ipv4(ip_str):
            return
        key = (ip_str, int(port_num or 22))
        if key in discovered_by_endpoint:
            return
        if key not in probe_candidates:
            probe_candidates[key] = {
                "ip": ip_str,
                "port": key[1],
                "user": user_str or "root",
                "via": via_tag,
                "paired_hint": paired_hint,
                "trusted_subnet": trusted_subnet,
                "hostname_hint": hostname_hint,
                "is_usb_hint": is_usb_hint,
            }
        else:
            if paired_hint and not probe_candidates[key]["paired_hint"]:
                probe_candidates[key]["paired_hint"] = paired_hint
            if trusted_subnet:
                probe_candidates[key]["trusted_subnet"] = True
            if hostname_hint and not probe_candidates[key]["hostname_hint"]:
                probe_candidates[key]["hostname_hint"] = hostname_hint
            if is_usb_hint:
                probe_candidates[key]["is_usb_hint"] = True

    for cand in usb_nic_candidates:
        _add_candidate(
            cand["ip"],
            22,
            "root",
            cand.get("via") or "USB网卡",
            trusted_subnet=True,
            is_usb_hint=True,
        )

    for n_ip, n_mac in arp_neighbors:
        if is_sipeed_usb_mac(n_mac):
            _add_candidate(
                n_ip,
                22,
                "root",
                "USB/MAC匹配",
                paired_hint=paired_macs.get(n_mac),
                trusted_subnet=True,
                is_usb_hint=True,
            )
        elif not usb_only and is_sipeed_mac(n_mac):
            b = paired_macs.get(n_mac)
            _add_candidate(
                n_ip,
                int(b.get("ssh_port") or 22) if b else 22,
                b.get("ssh_user", "root") if b else "root",
                "ARP匹配" if b else "MAC匹配",
                paired_hint=b,
                trusted_subnet=True,
            )

    paired_by_host = {
        (b.get("hostname") or "").strip().lower(): b
        for b in paired_boards
        if (b.get("hostname") or "").strip()
    }
    for hit in mdns_service_hits:
        ip_str = hit["ip"]
        if usb_only and not is_usb_ip(ip_str, detected_usb_ips):
            continue
        port_num = int(hit.get("port") or 22)
        host_short = str(hit.get("hostname") or "").strip()
        hint_pair = paired_by_host.get(host_short.lower())
        mac_hit = arp_mac_by_ip.get(ip_str, "")
        is_trusted_mdns = (
            hint_pair is not None
            or _is_nano_hostname(host_short)
            or _is_nano_hostname(hit.get("instance"))
            or is_sipeed_mac(mac_hit)
            or ip_str in detected_usb_ips
        )
        _add_candidate(
            ip_str,
            port_num,
            (hint_pair.get("ssh_user", "root") if hint_pair else "root"),
            "mDNS",
            paired_hint=hint_pair,
            trusted_subnet=is_trusted_mdns,
            hostname_hint=host_short,
            is_usb_hint=(ip_str in detected_usb_ips),
        )

    if not usb_only:
        for ip_str, port_num, host_short in os_mdns_hits:
            hint_pair = paired_by_host.get(host_short.lower())
            mac_hit = arp_mac_by_ip.get(ip_str, "")
            is_trusted_mdns = (
                hint_pair is not None
                or _is_nano_hostname(host_short)
                or is_sipeed_mac(mac_hit)
                or ip_str in detected_usb_ips
            )
            _add_candidate(
                ip_str,
                port_num,
                (hint_pair.get("ssh_user", "root") if hint_pair else "root"),
                "mDNS",
                paired_hint=hint_pair,
                trusted_subnet=is_trusted_mdns,
                hostname_hint=host_short,
                is_usb_hint=(ip_str in detected_usb_ips),
            )

        for n_ip, n_mac in arp_neighbors:
            if n_mac in paired_macs:
                b = paired_macs[n_mac]
                _add_candidate(
                    n_ip,
                    int(b.get("ssh_port") or 22),
                    b.get("ssh_user", "root"),
                    "ARP匹配",
                    paired_hint=b,
                )

        for b in paired_boards:
            if b.get("last_ip"):
                _add_candidate(
                    b["last_ip"],
                    int(b.get("ssh_port") or 22),
                    b.get("ssh_user", "root"),
                    "历史IP",
                    paired_hint=b,
                )

        if configured_host:
            _add_candidate(
                configured_host,
                configured_port,
                configured_user,
                "当前配置",
                trusted_subnet=(configured_host in KNOWN_DEDICATED_IPS or configured_host in detected_usb_ips),
                is_usb_hint=(configured_host in detected_usb_ips),
            )
        for dedicated_ip in KNOWN_DEDICATED_IPS:
            _add_candidate(
                dedicated_ip,
                22,
                "root",
                "直连默认",
                trusted_subnet=True,
                is_usb_hint=is_usb_ip(dedicated_ip, detected_usb_ips),
            )
    for extra_ip in extra_hosts or []:
        _add_candidate(
            extra_ip,
            22,
            "root",
            "指定地址",
            trusted_subnet=True,
            is_usb_hint=is_usb_ip(extra_ip, detected_usb_ips),
        )

    if enable_ssh_probe and probe_candidates:
        probe_timeout = (
            min(max(0.95, float(timeout_s)), 1.8)
            if usb_only
            else min(max(0.85, float(timeout_s) * 0.75), 1.5)
        )
        with ThreadPoolExecutor(max_workers=min(8, len(probe_candidates))) as pool:
            fut_map = {
                pool.submit(_probe_ssh_server_fingerprint, meta["ip"], meta["port"], probe_timeout): meta
                for meta in probe_candidates.values()
            }
            for fut in as_completed(fut_map):
                meta = fut_map[fut]
                fp = fut.result()
                if not fp:
                    continue
                matched_pair = find_paired_board(root_path, fingerprint=fp) or meta.get("paired_hint")
                trusted = is_trusted_fingerprint(root_path, fp)
                if not (trusted or meta.get("trusted_subnet")):
                    continue
                ip_str = meta["ip"]
                port_num = meta["port"]
                mac = arp_mac_by_ip.get(ip_str, "") or (matched_pair.get("mac", "") if matched_pair else "")
                hostname = (
                    (matched_pair.get("hostname", "") if matched_pair else "")
                    or meta.get("hostname_hint", "")
                    or "licheervnano"
                )
                vid = matched_pair.get("vehicle_id") if matched_pair else None
                ssh_user = (matched_pair.get("ssh_user") if matched_pair else None) or meta["user"]
                is_paired = is_paired_fingerprint(root_path, fp)
                entry_is_usb = (
                    bool(meta.get("is_usb_hint"))
                    or is_usb_ip(ip_str, detected_usb_ips)
                    or is_sipeed_usb_mac(mac)
                )
                entry = {
                    "ip": ip_str,
                    "wlan_ip": "" if entry_is_usb else ip_str,
                    "usb_ip": ip_str if entry_is_usb else "",
                    "is_usb": entry_is_usb,
                    "hostname": hostname,
                    "vehicle_id": vid,
                    "mac": mac,
                    "ssh_port": port_num,
                    "ssh_user": ssh_user,
                    "paired": is_paired,
                    "fingerprint": fp,
                    "onboard_running": False,
                    "via": meta["via"],
                }
                entry["display_label"] = format_discovered_board_label(entry)
                discovered_by_endpoint[(ip_str, port_num)] = entry

    results = list(discovered_by_endpoint.values())
    results.sort(
        key=lambda x: (
            bool(x.get("is_usb")) or is_usb_ip(x["ip"], detected_usb_ips),
            not bool(x.get("paired")),
            x["vehicle_id"] if x.get("vehicle_id") is not None else 999,
            x["ip"],
        )
    )
    return results
