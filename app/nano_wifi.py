"""@file nano_wifi.py
@brief LicheeRV Nano (AIC8800 / Sipeed 官方镜像) 无线网卡状态读取与 STA/AP 双模式配网工具。
@note 采用 SFTP 直接读写 /boot/wifi.* 配置文件（避免特殊字符密码引发 shell 转义问题），
      随后调用板端原生 /etc/init.d/S30wifi restart 热切换无线模式，不影响当前 USB 网卡会话。
"""

import ipaddress
import posixpath
import re
import time


WIFI_QUERY_CMD = (
    "echo '===HOST==='; hostname 2>/dev/null || true; "
    "echo '===BOOT==='; ls -1 /boot/wifi.* 2>/dev/null || true; "
    "echo '===ADDR==='; ip -4 -br addr 2>/dev/null || true; "
    "echo '===LINK==='; iw dev wlan0 link 2>/dev/null || true; "
    "echo '===AP==='; grep -E '^ssid=' /etc/hostapd.conf 2>/dev/null || true"
)


def parse_board_wifi_status(raw_text):
    """解析板端网卡地址、Wi-Fi 模式（STA/AP）、当前连接热点与信号强度。"""
    sections = {}
    current = None
    for line in (raw_text or "").splitlines():
        stripped = line.strip()
        if stripped.startswith("===") and stripped.endswith("==="):
            current = stripped.strip("=")
            sections[current] = []
        elif current is not None:
            sections[current].append(stripped)

    hostname = next((x for x in sections.get("HOST", []) if x), "")
    boot_files = set(sections.get("BOOT", []))
    if "/boot/wifi.sta" in boot_files:
        mode = "sta"
    elif "/boot/wifi.ap" in boot_files:
        mode = "ap"
    else:
        mode = "disabled"

    interfaces = {}
    for line in sections.get("ADDR", []):
        parts = line.split()
        if len(parts) >= 3:
            iface = parts[0].split("@", 1)[0]
            for token in parts[2:]:
                if "/" in token:
                    ip_part = token.split("/", 1)[0]
                    try:
                        ipaddress.IPv4Address(ip_part)
                        interfaces[iface] = ip_part
                        break
                    except ValueError:
                        continue

    ssid = ""
    signal_dbm = None
    freq_mhz = None
    connected = False
    link_lines = sections.get("LINK", [])
    for line in link_lines:
        if line.startswith("Connected to "):
            connected = True
        elif line.startswith("SSID:"):
            ssid = line.split("SSID:", 1)[1].strip()
        elif line.startswith("signal:"):
            m = re.search(r"(-?\d+)\s*dBm", line)
            if m:
                signal_dbm = int(m.group(1))
        elif line.startswith("freq:"):
            m = re.search(r"(\d+)", line)
            if m:
                freq_mhz = int(m.group(1))

    if mode == "ap" and not ssid:
        for line in sections.get("AP", []):
            if line.startswith("ssid="):
                ssid = line.split("=", 1)[1].strip()
                break

    return {
        "hostname": hostname,
        "mdns": f"{hostname}.local" if hostname else "",
        "mode": mode,
        "connected": connected if mode == "sta" else bool(interfaces.get("wlan0")),
        "ssid": ssid,
        "signal_dbm": signal_dbm,
        "freq_mhz": freq_mhz,
        "wlan_ip": interfaces.get("wlan0", ""),
        "interfaces": interfaces,
    }


def format_wifi_summary(status):
    """生成适合终端和界面日志展示的多行中文无线状态说明。"""
    mode_map = {
        "sta": "STA 模式（连接外部路由器 / 手机热点）",
        "ap": "AP 模式（Nano 自发热点，电脑直连）",
        "disabled": "未启用开机无线模式",
    }
    lines = [
        f"主机名 / mDNS : {status['hostname'] or '未知'}"
        + (f" ({status['mdns']})" if status["mdns"] else ""),
        f"当前无线模式  : {mode_map.get(status['mode'], status['mode'])}",
    ]
    if status["ssid"]:
        sig = f" · 信号 {status['signal_dbm']} dBm" if status["signal_dbm"] is not None else ""
        freq = f" · {status['freq_mhz']} MHz" if status["freq_mhz"] is not None else ""
        lines.append(f"Wi-Fi 名称    : {status['ssid']}{freq}{sig}")
    lines.append(f"wlan0 无线 IP : {status['wlan_ip'] or '(未获取到 IPv4)'}")
    other_ifaces = [
        f"{k}={v}" for k, v in sorted(status["interfaces"].items()) if k != "wlan0"
    ]
    if other_ifaces:
        lines.append("其他网卡地址  : " + ", ".join(other_ifaces))
    return "\n".join(lines)


def validate_wifi_params(mode, ssid, password="", ipv4_prefix="192.168.42"):
    """校验 Wi-Fi 模式、SSID、WPA2 密码与 AP 网段前缀。"""
    if mode not in ("sta", "ap"):
        raise ValueError("无线模式仅支持 sta（连路由器/热点）或 ap（板端自发热点）")
    ssid = (ssid or "").strip()
    if not ssid or "\n" in ssid or "\r" in ssid:
        raise ValueError("请填写合法的 Wi-Fi 名称（SSID）")
    if len(ssid.encode("utf-8")) > 32:
        raise ValueError("Wi-Fi 名称长度不能超过 32 字节")
    password = password or ""
    if "\n" in password or "\r" in password:
        raise ValueError("Wi-Fi 密码不能包含换行符")
    if mode == "ap" and not (8 <= len(password) <= 63):
        raise ValueError("AP 自发热点模式要求 WPA2 密码长度为 8–63 位")
    if mode == "sta" and password and not (8 <= len(password) <= 63):
        raise ValueError("WPA/WPA2 Wi-Fi 密码长度须为 8–63 位（开放网络请留空）")

    clean_prefix = (ipv4_prefix or "192.168.42").strip()
    if mode == "ap":
        parts = clean_prefix.split(".")
        if len(parts) != 3 or not all(p.isdigit() and 0 <= int(p) <= 254 for p in parts):
            raise ValueError("AP 网段前缀须为三段式 IPv4（例如 192.168.42，板端将固定为 .1）")
    return ssid, password, clean_prefix


def query_wifi_status(client):
    """通过已连接的 Paramiko SSHClient 读取板端实时无线状态。"""
    _, stdout, _ = client.exec_command(WIFI_QUERY_CMD, timeout=8)
    text = stdout.read().decode("utf-8", "replace")
    return parse_board_wifi_status(text)


def _sftp_remove_if_exists(sftp, remote_path):
    try:
        sftp.remove(remote_path)
    except OSError:
        pass


def _sftp_write_text(sftp, remote_path, content, mode=0o600):
    with sftp.open(remote_path, "wb") as handle:
        handle.write(content.encode("utf-8"))
    try:
        sftp.chmod(remote_path, mode)
    except OSError:
        pass


def apply_wifi_config(client, mode, ssid, password="", ipv4_prefix="192.168.42", wait_s=12.0):
    """通过 SFTP 安全写入 /boot/wifi.* 并重启板端 S30wifi 服务，等待并返回新无线状态。"""
    ssid, password, clean_prefix = validate_wifi_params(mode, ssid, password, ipv4_prefix)

    with client.open_sftp() as sftp:
        sftp.get_channel().settimeout(15)
        for stale in (
            "/boot/wifi.sta",
            "/boot/wifi.ap",
            "/boot/wifi.mon",
            "/boot/wifi.nodhcp",
            "/boot/wpa_supplicant.conf",
            "/boot/hostapd.conf",
            "/etc/udhcpd.wlan0.conf",
        ):
            _sftp_remove_if_exists(sftp, stale)

        _sftp_write_text(sftp, "/boot/wifi.ssid", ssid, mode=0o644)
        if password:
            _sftp_write_text(sftp, "/boot/wifi.pass", password, mode=0o600)
        else:
            _sftp_remove_if_exists(sftp, "/boot/wifi.pass")
            open_conf = (
                "ctrl_interface=/var/run/wpa_supplicant\n"
                "network={\n"
                f'    ssid="{ssid}"\n'
                "    key_mgmt=NONE\n"
                "}\n"
            )
            _sftp_write_text(sftp, "/boot/wpa_supplicant.conf", open_conf, mode=0o600)

        if mode == "sta":
            _sftp_write_text(sftp, posixpath.join("/boot", "wifi.sta"), "", mode=0o644)
            _sftp_remove_if_exists(sftp, "/boot/wifi.ipv4_prefix")
        else:
            _sftp_write_text(sftp, posixpath.join("/boot", "wifi.ap"), "", mode=0o644)
            _sftp_write_text(sftp, "/boot/wifi.ipv4_prefix", clean_prefix, mode=0o644)

    _, stdout, stderr = client.exec_command(
        "sync && /etc/init.d/S30wifi restart >/tmp/drone-lab-wifi.log 2>&1",
        timeout=20,
    )
    code = stdout.channel.recv_exit_status()
    if code != 0:
        err = stderr.read().decode("utf-8", "replace").strip()
        raise RuntimeError(f"S30wifi 重启返回非零状态 ({code})：{err}")

    deadline = time.monotonic() + max(2.0, float(wait_s))
    status = query_wifi_status(client)
    while time.monotonic() < deadline:
        if status["wlan_ip"]:
            if mode == "ap" and status["wlan_ip"] == f"{clean_prefix}.1":
                break
            if mode == "sta" and (status["ssid"] == ssid or status["connected"]):
                break
        time.sleep(1.0)
        status = query_wifi_status(client)
    return status
