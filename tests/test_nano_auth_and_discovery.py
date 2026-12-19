"""验证 Nano 免密 Ed25519 密钥对、DHCP 换 IP 主机指纹自愈、authorized_keys 幂等写入与多通道局域网自动发现。"""

from __future__ import annotations

import io
import json
import socket
import threading

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ed25519
import paramiko
import pytest

from app.nano_auth import (
    TrustedAwareHostKeyPolicy,
    compute_host_key_fingerprint,
    connect_nano_ssh,
    ensure_local_ed25519_keypair,
    find_paired_board,
    install_authorized_key,
    known_hosts_path,
    load_local_pkey,
    load_paired_boards,
    normalize_mac,
    record_known_host_key,
    upsert_paired_board,
)
from app.nano_discovery import (
    PROBE_PAYLOAD,
    discover_nano_boards,
    format_discovered_board_label,
    parse_arp_table,
)
from app.onboard_panel import OnboardPanel
from PySide6.QtWidgets import QApplication


@pytest.fixture(scope="module")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


def _make_ed25519_pkey() -> paramiko.Ed25519Key:
    priv = ed25519.Ed25519PrivateKey.generate()
    pem = priv.private_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PrivateFormat.OpenSSH,
        encryption_algorithm=serialization.NoEncryption(),
    )
    return paramiko.Ed25519Key.from_private_key(io.StringIO(pem.decode("utf-8")))


def test_ed25519_keypair_generation_and_idempotent_reload(tmp_path):
    priv_path, pub_path, pub_line = ensure_local_ed25519_keypair(tmp_path)
    assert priv_path.is_file()
    assert pub_path.is_file()
    assert pub_line.startswith("ssh-ed25519 ")

    priv_path_2, pub_path_2, pub_line_2 = ensure_local_ed25519_keypair(tmp_path)
    assert priv_path_2 == priv_path
    assert pub_path_2 == pub_path
    assert pub_line_2 == pub_line

    loaded = load_local_pkey(tmp_path)
    assert loaded is not None
    assert loaded.get_base64() == pub_line.split()[1]


def test_paired_boards_registry_upsert_and_lookup(tmp_path):
    assert normalize_mac("48-DA-35-6E-84-55") == "48:da:35:6e:84:55"
    assert normalize_mac("00:00:00:00:00:00") == ""
    assert normalize_mac("bad-mac") == ""

    key_a = _make_ed25519_pkey()
    fp_a = compute_host_key_fingerprint(key_a)
    rec = upsert_paired_board(
        tmp_path,
        fingerprint=fp_a,
        key_type=key_a.get_name(),
        key_base64=key_a.get_base64(),
        hostname="licheervnano-8455",
        vehicle_id=1,
        mac="48-DA-35-6E-84-55",
        last_ip="192.168.1.88",
    )
    assert rec["vehicle_id"] == 1
    assert rec["mac"] == "48:da:35:6e:84:55"

    # DHCP 更新同一块开发板的 IP 时，保留机号与主机名并原地更新 last_ip
    upsert_paired_board(tmp_path, fingerprint=fp_a, last_ip="192.168.1.105")
    boards = load_paired_boards(tmp_path)
    assert len(boards) == 1
    assert boards[0]["last_ip"] == "192.168.1.105"
    assert boards[0]["vehicle_id"] == 1
    assert find_paired_board(tmp_path, mac="48:da:35:6e:84:55")["fingerprint"] == fp_a
    assert find_paired_board(tmp_path, hostname="LICHEERVNANO-8455")["fingerprint"] == fp_a
    assert find_paired_board(tmp_path, ip="192.168.1.105")["fingerprint"] == fp_a

    # 同一块板在 known_hosts 中登记过 USB 地址 10.132.85.1 时，按 USB IP 也能反查到配对记录
    record_known_host_key(tmp_path, "10.132.85.1", key_a, raw_ip="10.132.85.1")
    assert find_paired_board(tmp_path, ip="10.132.85.1")["fingerprint"] == fp_a


def test_connect_nano_ssh_prefers_pkey_and_heals_paired_dhcp_swap(tmp_path):
    ensure_local_ed25519_keypair(tmp_path)
    board0_key = _make_ed25519_pkey()
    board1_key = _make_ed25519_pkey()
    untrusted_key = _make_ed25519_pkey()

    fp0 = compute_host_key_fingerprint(board0_key)
    fp1 = compute_host_key_fingerprint(board1_key)
    upsert_paired_board(tmp_path, fingerprint=fp0, hostname="nano-0", vehicle_id=0)
    upsert_paired_board(tmp_path, fingerprint=fp1, hostname="nano-1", vehicle_id=1)
    record_known_host_key(tmp_path, "192.168.1.50", board0_key, raw_ip="192.168.1.50")

    calls = []

    class SwapClient:
        def __init__(self, target_key):
            self.target_key = target_key
            self.host_keys = paramiko.HostKeys()
            self.closed = False

        def load_host_keys(self, filename):
            self.host_keys.load(filename)

        def get_host_keys(self):
            return self.host_keys

        def set_missing_host_key_policy(self, policy):
            self.policy = policy

        def connect(self, host, **kwargs):
            calls.append(dict(host=host, has_pkey=kwargs.get("pkey") is not None, pwd=kwargs.get("password")))
            expected = self.host_keys.lookup(host)
            if expected and expected.get(self.target_key.get_name()) != self.target_key:
                old_key = next(iter(expected.values()))
                raise paramiko.BadHostKeyException(host, self.target_key, old_key)

        def get_transport(self):
            return self

        def set_keepalive(self, s):
            pass

        def get_remote_server_key(self):
            return self.target_key

        def close(self):
            self.closed = True

    # 路由器把 192.168.1.50 分配给了另一块已配对开发板 board1_key：应自动刷新 known_hosts 并用免密私钥重连成功
    password_prompted = False

    def _never_prompt():
        nonlocal password_prompted
        password_prompted = True
        return "unexpected"

    client = connect_nano_ssh(
        tmp_path,
        "192.168.1.50",
        password_provider=_never_prompt,
        ssh_client_factory=lambda: SwapClient(board1_key),
    )
    assert client is not None
    assert not password_prompted
    assert len(calls) == 2 and all(c["has_pkey"] for c in calls)
    assert find_paired_board(tmp_path, fingerprint=fp1)["last_ip"] == "192.168.1.50"

    # 若未知主机占用 192.168.1.50（指纹不在配对库），必须立即抛出 BadHostKeyException 拒绝连接
    with pytest.raises(paramiko.BadHostKeyException):
        connect_nano_ssh(
            tmp_path,
            "192.168.1.50",
            ssh_client_factory=lambda: SwapClient(untrusted_key),
        )


def test_trusted_aware_policy_auto_accepts_paired_board_on_new_wifi_ip(tmp_path):
    board_key = _make_ed25519_pkey()
    fp = compute_host_key_fingerprint(board_key)
    upsert_paired_board(tmp_path, fingerprint=fp, hostname="licheervnano-8455", vehicle_id=0)

    prompted = []

    class Delegate(paramiko.MissingHostKeyPolicy):
        def missing_host_key(self, client, hostname, key):
            prompted.append(hostname)

    dummy_client = paramiko.SSHClient()
    policy = TrustedAwareHostKeyPolicy(tmp_path, Delegate(), raw_ip="192.168.42.1")
    policy.missing_host_key(dummy_client, "192.168.42.1", board_key)
    assert prompted == []
    assert known_hosts_path(tmp_path).is_file()
    assert find_paired_board(tmp_path, fingerprint=fp)["last_ip"] == "192.168.42.1"


def test_install_authorized_key_deduplicates_and_preserves_other_keys():
    class MemSftp:
        def __init__(self, files):
            self.files = files

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def get_channel(self):
            return self

        def settimeout(self, t):
            pass

        def open(self, path, mode):
            if "r" in mode:
                if path not in self.files:
                    raise OSError("missing")
                return io.BytesIO(self.files[path])

            buf = io.BytesIO()
            files = self.files

            class Writer:
                def __enter__(self_w):
                    return self_w

                def __exit__(self_w, *a):
                    files[path] = buf.getvalue()

                def write(self_w, data):
                    buf.write(data)

            return Writer()

        def chmod(self, path, mode):
            pass

    class ExitZero:
        def recv_exit_status(self):
            return 0

    class Out(io.BytesIO):
        channel = ExitZero()

    class MemClient:
        def __init__(self):
            self.files = {
                "/root/.ssh/authorized_keys": (
                    b"ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOtherKey user@other\n"
                    b"ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIMyKey old-comment\n"
                )
            }

        def exec_command(self, cmd, **kwargs):
            if "pwd" in cmd:
                return None, Out(b"/root\n"), Out(b"")
            if cmd.startswith("mv "):
                self.files["/root/.ssh/authorized_keys"] = self.files.pop("/root/.ssh/authorized_keys.tmp")
            return None, Out(b""), Out(b"")

        def open_sftp(self):
            return MemSftp(self.files)

    mc = MemClient()
    path = install_authorized_key(mc, "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIMyKey drone-lab@pc")
    assert path == "/root/.ssh/authorized_keys"
    lines = mc.files["/root/.ssh/authorized_keys"].decode("utf-8").splitlines()
    assert lines == [
        "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOtherKey user@other",
        "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIMyKey drone-lab@pc",
    ]


def test_parse_arp_table_windows_format():
    sample = """
Interface: 192.168.1.119 --- 0x5
  Internet Address      Physical Address      Type
  192.168.1.1           f4-2a-7d-60-d9-3c     dynamic
  192.168.1.88          48-da-35-6e-84-55     dynamic
  192.168.1.255         ff-ff-ff-ff-ff-ff     static
  224.0.0.251           01-00-5e-00-00-fb     static
  255.255.255.255       ff-ff-ff-ff-ff-ff     static
"""
    ifaces, neighbors = parse_arp_table(sample)
    assert ifaces == [("192.168.1.119", "192.168.1.255")]
    assert ("192.168.1.88", "48:da:35:6e:84:55") in neighbors
    assert all(not ip.startswith("224.") and not ip.endswith(".255") for ip, _ in neighbors)


def test_discover_nano_boards_via_udp_beacon_socket(tmp_path, monkeypatch):
    import app.nano_discovery as disc

    key = _make_ed25519_pkey()
    fp = compute_host_key_fingerprint(key)
    upsert_paired_board(
        tmp_path,
        fingerprint=fp,
        hostname="licheervnano-8455",
        vehicle_id=2,
        mac="48:da:35:6e:84:55",
        last_ip="192.168.1.88",
    )

    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind(("127.0.0.1", 0))
    port = srv.getsockname()[1]
    stop_evt = threading.Event()

    def _serve():
        srv.settimeout(0.1)
        while not stop_evt.is_set():
            try:
                data, peer = srv.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            if data.startswith(b"DRONELAB_DISCOVER"):
                reply = json.dumps(
                    {
                        "schema": 1,
                        "type": "drone_beacon",
                        "board": "licheervnano",
                        "arch": "riscv64",
                        "hostname": "licheervnano-8455",
                        "vehicle": 2,
                        "wlan_ip": "192.168.1.88",
                        "usb_ip": "10.132.85.1",
                        "mac": "48:da:35:6e:84:55",
                        "ssh_port": 22,
                        "ssh_user": "root",
                        "onboard_running": True,
                    }
                ).encode("utf-8")
                srv.sendto(reply, peer)
                break

    th = threading.Thread(target=_serve, daemon=True)
    th.start()
    try:
        monkeypatch.setattr(disc, "read_system_arp_table", lambda: ([], []))
        monkeypatch.setattr(disc, "_is_usable_unicast_ipv4", lambda ip: ip == "127.0.0.1")
        boards = discover_nano_boards(
            tmp_path,
            timeout_s=0.4,
            beacon_port=port,
            extra_hosts=["127.0.0.1"],
            enable_mdns=False,
            enable_ssh_probe=False,
        )
    finally:
        stop_evt.set()
        srv.close()
        th.join(timeout=1.0)

    assert len(boards) == 1
    b = boards[0]
    assert b["hostname"] == "licheervnano-8455"
    assert b["vehicle_id"] == 2
    assert b["paired"] is True
    assert b["onboard_running"] is True
    assert "机号 #2" in format_discovered_board_label(b)
    assert "免密已配对" in b["display_label"]


def test_onboard_panel_target_selector_syncs_discovered_board(tmp_path, qapp):
    key = _make_ed25519_pkey()
    fp = compute_host_key_fingerprint(key)
    upsert_paired_board(
        tmp_path,
        fingerprint=fp,
        hostname="licheervnano-8455",
        vehicle_id=3,
        mac="48:da:35:6e:84:55",
        last_ip="192.168.1.99",
    )
    cfg_dir = tmp_path / "onboard" / "config"
    cfg_dir.mkdir(parents=True)
    (cfg_dir / "onboard_example.json").write_text("{}", encoding="utf-8")

    received = []
    state = {"host": "", "port": 22, "user": "root"}

    def _setter(item):
        received.append(item)
        state["host"] = item["ip"]
        state["port"] = item["ssh_port"]
        state["user"] = item["ssh_user"]

    panel = OnboardPanel(
        tmp_path,
        credentials_provider=lambda: (dict(state), ""),
        target_setter=_setter,
    )
    try:
        assert panel.target_combo.count() == 1
        panel.apply_selected_target()
        assert len(received) == 1
        assert received[0]["ip"] == "192.168.1.99"
        assert received[0]["vehicle_id"] == 3
        assert "Ed25519 免密" in panel.target_badge.text()
    finally:
        panel.close()


def test_parse_ipconfig_usb_candidates_en_and_zh():
    from app.nano_discovery import parse_ipconfig_usb_candidates

    sample = """
Windows IP Configuration

Ethernet adapter 以太网 3:

   Connection-specific DNS Suffix  . :
   Description . . . . . . . . . . . : UsbNcm Host Device
   Physical Address. . . . . . . . . : 48-DA-35-00-11-22
   DHCP Enabled. . . . . . . . . . . : Yes
   IPv4 Address. . . . . . . . . . . : 10.74.213.100(Preferred)
   Subnet Mask . . . . . . . . . . . : 255.255.255.0
   DHCP Server . . . . . . . . . . . : 10.74.213.1
   Default Gateway . . . . . . . . . :

以太网适配器 以太网 4:

   描述. . . . . . . . . . . . . . . : 远程 NDIS 兼容设备 #2
   IPv4 地址 . . . . . . . . . . . . : 10.201.19.105(首选)
   子网掩码  . . . . . . . . . . . . : 255.255.255.0
   默认网关. . . . . . . . . . . . . :

Ethernet adapter Disconnected USB:

   Media State . . . . . . . . . . . : Media disconnected
   Description . . . . . . . . . . . : Remote NDIS Compatible Device

Ethernet adapter 以太网 8:

   Description . . . . . . . . . . . : Remote NDIS based Internet Sharing Device #5
   IPv4 Address. . . . . . . . . . . : 10.74.214.100(Preferred)
   Subnet Mask . . . . . . . . . . . : 255.255.255.0
   DHCP Server . . . . . . . . . . . : 10.74.214.1
   Default Gateway . . . . . . . . . :

Unknown adapter Tailscale:

   Description . . . . . . . . . . . : Tailscale Tunnel
   IPv4 Address. . . . . . . . . . . : 100.125.225.44(Preferred)
   Subnet Mask . . . . . . . . . . . : 255.255.255.255

Wireless LAN adapter Wi-Fi:

   Description . . . . . . . . . . . : Intel(R) Wi-Fi 6E AX211 160MHz
   IPv4 Address. . . . . . . . . . . : 192.168.1.50(Preferred)
   Subnet Mask . . . . . . . . . . . : 255.255.255.0
   DHCP Server . . . . . . . . . . . : 192.168.1.1
"""
    bcasts, usb_cands = parse_ipconfig_usb_candidates(sample)
    assert ("10.74.213.100", "10.74.213.255") in bcasts
    assert ("10.201.19.105", "10.201.19.255") in bcasts
    assert ("192.168.1.50", "192.168.1.255") in bcasts
    assert all(ip != "100.125.225.44" for ip, _ in bcasts)
    ips = [item["ip"] for item in usb_cands]
    assert ips == ["10.74.213.1", "10.201.19.1", "10.74.214.1"]
    assert all(item["via"] == "USB网卡" for item in usb_cands)


def test_mdns_query_and_compressed_response_parser():
    import struct
    from app.nano_discovery import _encode_dns_name, build_mdns_query, parse_mdns_response

    query = build_mdns_query([("_ssh._tcp.local", 12), ("licheervnano.local", 1)], unicast_response=True)
    txid, flags, qdcount, ancount, _, _ = struct.unpack("!HHHHHH", query[:12])
    assert (txid, flags, qdcount, ancount) == (0, 0, 2, 0)
    assert query.endswith(struct.pack("!HH", 1, 0x8001))

    # 构造带 RFC 1035 压缩指针的 PTR + SRV + A mDNS 响应
    pkt = bytearray(struct.pack("!HHHHHH", 0, 0x8400, 0, 3, 0, 0))
    svc_offset = len(pkt)
    pkt.extend(_encode_dns_name("_ssh._tcp.local"))
    inst_rdata = _encode_dns_name("licheervnano-9a1b")[:-1] + struct.pack("!H", 0xC000 | svc_offset)
    pkt.extend(struct.pack("!HHIH", 12, 1, 120, len(inst_rdata)))
    inst_offset = len(pkt)
    pkt.extend(inst_rdata)

    # SRV record pointing to licheervnano-9a1b.local:22
    pkt.extend(struct.pack("!H", 0xC000 | inst_offset))
    target_bytes = _encode_dns_name("licheervnano-9a1b.local")
    srv_rdata = struct.pack("!HHH", 0, 0, 22) + target_bytes
    pkt.extend(struct.pack("!HHIH", 33, 1, 120, len(srv_rdata)))
    target_offset = len(pkt) + 6
    pkt.extend(srv_rdata)

    # A record for licheervnano-9a1b.local -> 192.168.50.77
    pkt.extend(struct.pack("!H", 0xC000 | target_offset))
    pkt.extend(struct.pack("!HHIH", 1, 1, 120, 4))
    pkt.extend(socket.inet_aton("192.168.50.77"))

    parsed = parse_mdns_response(bytes(pkt))
    assert ("_ssh._tcp.local", "licheervnano-9a1b._ssh._tcp.local") in parsed["ptrs"]
    assert parsed["srvs"]["licheervnano-9a1b._ssh._tcp.local"] == (22, "licheervnano-9a1b.local")
    assert parsed["a_records"]["licheervnano-9a1b.local"] == ["192.168.50.77"]

    # 循环压缩指针与截断报文必须安全降级为空结果
    cyclic = struct.pack("!HHHHHH", 0, 0x8400, 0, 1, 0, 0) + struct.pack("!H", 0xC00C)
    assert parse_mdns_response(cyclic) == {"ptrs": [], "srvs": {}, "a_records": {}}


def test_discover_brand_new_unpaired_usb_board(tmp_path, monkeypatch):
    import app.nano_discovery as disc

    key = _make_ed25519_pkey()
    fp = compute_host_key_fingerprint(key)

    monkeypatch.setattr(
        disc,
        "read_windows_usb_nic_candidates",
        lambda: (
            [("10.74.213.100", "10.74.213.255")],
            [{"ip": "10.74.213.1", "local_ip": "10.74.213.100", "broadcast": "10.74.213.255", "description": "UsbNcm Host Device", "via": "USB网卡"}],
        ),
    )
    monkeypatch.setattr(
        disc,
        "read_system_arp_table",
        lambda: ([], [("10.74.213.1", "48:da:35:6e:9a:1b")]),
    )
    monkeypatch.setattr(
        disc,
        "_probe_ssh_server_fingerprint",
        lambda ip, port=22, timeout_s=0.75: fp if ip == "10.74.213.1" else "",
    )

    boards = discover_nano_boards(tmp_path, timeout_s=0.4, usb_only=True)
    assert len(boards) == 1
    b = boards[0]
    assert b["ip"] == "10.74.213.1"
    assert b["is_usb"] is True
    assert b["usb_ip"] == "10.74.213.1"
    assert b["wlan_ip"] == ""
    assert b["paired"] is False
    assert b["mac"] == "48:da:35:6e:9a:1b"
    assert b["display_label"].startswith("[USB]")
    assert "待配对" in b["display_label"]


def test_discover_brand_new_unpaired_board_via_mdns_filters_non_nano(tmp_path, monkeypatch):
    import app.nano_discovery as disc

    fp_nano = compute_host_key_fingerprint(_make_ed25519_pkey())
    fp_other = compute_host_key_fingerprint(_make_ed25519_pkey())

    monkeypatch.setattr(disc, "read_windows_usb_nic_candidates", lambda: ([], []))
    monkeypatch.setattr(disc, "read_system_arp_table", lambda: ([], []))
    monkeypatch.setattr(disc, "_probe_udp_beacons", lambda *a, **kw: [])
    monkeypatch.setattr(disc, "_resolve_mdns_hosts_bounded", lambda *a, **kw: [])
    monkeypatch.setattr(
        disc,
        "_probe_mdns_services",
        lambda *a, **kw: [
            {"ip": "192.168.50.77", "port": 22, "hostname": "licheervnano-9a1b", "instance": "licheervnano-9a1b._ssh._tcp.local", "via": "mDNS"},
            {"ip": "192.168.50.99", "port": 22, "hostname": "random-laptop", "instance": "random-laptop._ssh._tcp.local", "via": "mDNS"},
        ],
    )
    monkeypatch.setattr(
        disc,
        "_probe_ssh_server_fingerprint",
        lambda ip, port=22, timeout_s=0.75: fp_nano if ip == "192.168.50.77" else (fp_other if ip == "192.168.50.99" else ""),
    )

    boards = discover_nano_boards(tmp_path, timeout_s=0.4, enable_mdns=True, enable_ssh_probe=True)
    assert [b["ip"] for b in boards] == ["192.168.50.77"]
    assert boards[0]["hostname"] == "licheervnano-9a1b"
    assert boards[0]["via"] == "mDNS"
    assert boards[0]["is_usb"] is False
    assert "[无线]" in boards[0]["display_label"]
