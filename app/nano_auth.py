"""@file nano_auth.py
@brief LicheeRV Nano 本机 Ed25519 密钥对管理、已配对开发板主机指纹库与统一免密优先 SSH 连接。
@note 私钥、公钥与配对记录仅保存在本地 config/ 目录并由 .gitignore 忽略，不写入明文密码。
"""

from __future__ import annotations

import base64
from datetime import datetime, timezone
import hashlib
import io
import json
import os
from pathlib import Path
import socket
import threading

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ed25519
import paramiko


KEY_FILENAME = "drone_lab_ed25519"
PUB_FILENAME = "drone_lab_ed25519.pub"
PAIRED_BOARDS_FILENAME = "paired_boards.json"
KNOWN_HOSTS_FILENAME = "known_hosts"

_REGISTRY_LOCK = threading.RLock()


def normalize_mac(mac: str | None) -> str:
    """将网卡 MAC 地址归一化为小写冒号分隔格式（aa:bb:cc:dd:ee:ff）；无效值返回空字符串。"""
    raw = (mac or "").strip().lower().replace("-", ":")
    if not raw:
        return ""
    parts = raw.split(":")
    if len(parts) != 6:
        return ""
    try:
        normalized = [f"{int(part, 16):02x}" for part in parts if 1 <= len(part) <= 2]
    except ValueError:
        return ""
    if len(normalized) != 6:
        return ""
    joined = ":".join(normalized)
    if joined == "00:00:00:00:00:00":
        return ""
    return joined


def compute_host_key_fingerprint(key: paramiko.PKey) -> str:
    """计算服务器 SSH 主机公钥的 OpenSSH 标准 SHA256 指纹（形如 SHA256:...）。"""
    digest = base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode("ascii").rstrip("=")
    return f"SHA256:{digest}"


def host_entry_name(host: str, port: int = 22) -> str:
    """按 OpenSSH known_hosts 规范格式化主机名与端口键。"""
    clean_host = (host or "").strip()
    port_num = int(port or 22)
    return clean_host if port_num == 22 else f"[{clean_host}]:{port_num}"


def keypair_paths(root: str | Path) -> tuple[Path, Path]:
    """返回本机 Ed25519 私钥和公钥在项目 config/ 下的标准路径。"""
    cfg_dir = Path(root) / "config"
    return cfg_dir / KEY_FILENAME, cfg_dir / PUB_FILENAME


def paired_boards_path(root: str | Path) -> Path:
    """返回本地已配对开发板元数据记录文件路径。"""
    return Path(root) / "config" / PAIRED_BOARDS_FILENAME


def known_hosts_path(root: str | Path) -> Path:
    """返回本地 SSH known_hosts 文件路径。"""
    return Path(root) / "config" / KNOWN_HOSTS_FILENAME


def _atomic_write_bytes(path: Path, data: bytes, mode: int | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
    tmp.write_bytes(data)
    if mode is not None:
        try:
            os.chmod(tmp, mode)
        except OSError:
            pass
    tmp.replace(path)
    if mode is not None:
        try:
            os.chmod(path, mode)
        except OSError:
            pass


def ensure_local_ed25519_keypair(root: str | Path) -> tuple[Path, Path, str]:
    """确保本机存在可用的 Ed25519 密钥对；若缺失或损坏则自动生成并返回 (私钥路径, 公钥路径, 公钥单行文本)。"""
    with _REGISTRY_LOCK:
        priv_path, pub_path = keypair_paths(root)
        comment = f"drone-lab@{socket.gethostname() or 'host'}"
        if priv_path.is_file():
            try:
                pkey = paramiko.Ed25519Key.from_private_key_file(str(priv_path))
                expected_pub = f"{pkey.get_name()} {pkey.get_base64()} {comment}"
                if pub_path.is_file():
                    existing_pub = pub_path.read_text(encoding="utf-8").strip()
                    parts = existing_pub.split()
                    if len(parts) >= 2 and parts[0] == pkey.get_name() and parts[1] == pkey.get_base64():
                        return priv_path, pub_path, existing_pub
                _atomic_write_bytes(pub_path, (expected_pub + "\n").encode("utf-8"), mode=0o644)
                return priv_path, pub_path, expected_pub
            except Exception:
                pass

        private_key = ed25519.Ed25519PrivateKey.generate()
        priv_bytes = private_key.private_bytes(
            encoding=serialization.Encoding.PEM,
            format=serialization.PrivateFormat.OpenSSH,
            encryption_algorithm=serialization.NoEncryption(),
        )
        pub_raw = private_key.public_key().public_bytes(
            encoding=serialization.Encoding.OpenSSH,
            format=serialization.PublicFormat.OpenSSH,
        ).decode("ascii").strip()
        pub_line = f"{pub_raw} {comment}"
        _atomic_write_bytes(priv_path, priv_bytes, mode=0o600)
        _atomic_write_bytes(pub_path, (pub_line + "\n").encode("utf-8"), mode=0o644)
        return priv_path, pub_path, pub_line


def load_local_pkey(root: str | Path, *, auto_create: bool = False) -> paramiko.Ed25519Key | None:
    """加载本机 Ed25519 私钥对象；默认仅在密钥已存在时加载，auto_create=True 时自动创建。"""
    priv_path, _ = keypair_paths(root)
    if not priv_path.is_file():
        if not auto_create:
            return None
        ensure_local_ed25519_keypair(root)
    try:
        raw_text = priv_path.read_text(encoding="utf-8")
        return paramiko.Ed25519Key.from_private_key(io.StringIO(raw_text))
    except Exception:
        if auto_create:
            ensure_local_ed25519_keypair(root)
            raw_text = priv_path.read_text(encoding="utf-8")
            return paramiko.Ed25519Key.from_private_key(io.StringIO(raw_text))
        return None


def load_paired_boards(root: str | Path) -> list[dict]:
    """读取 config/paired_boards.json 中的已配对开发板列表；不存在或损坏时返回空列表。"""
    with _REGISTRY_LOCK:
        path = paired_boards_path(root)
        if not path.is_file():
            return []
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError, TypeError):
            return []
        raw_boards = payload.get("boards", []) if isinstance(payload, dict) else []
        if not isinstance(raw_boards, list):
            return []
        cleaned = []
        for item in raw_boards:
            if not isinstance(item, dict):
                continue
            fp = str(item.get("fingerprint") or "").strip()
            if not fp:
                continue
            vid = item.get("vehicle_id")
            if isinstance(vid, bool) or not isinstance(vid, int):
                try:
                    vid = int(vid) if vid is not None else None
                except (ValueError, TypeError):
                    vid = None
            cleaned.append(
                {
                    "fingerprint": fp,
                    "key_type": str(item.get("key_type") or "").strip(),
                    "key_base64": str(item.get("key_base64") or "").strip(),
                    "hostname": str(item.get("hostname") or "").strip(),
                    "vehicle_id": vid,
                    "mac": normalize_mac(item.get("mac")),
                    "last_ip": str(item.get("last_ip") or "").strip(),
                    "ssh_port": int(item.get("ssh_port") or 22),
                    "ssh_user": str(item.get("ssh_user") or "root").strip() or "root",
                    "paired_at": str(item.get("paired_at") or "").strip(),
                }
            )
        return cleaned


def save_paired_boards(root: str | Path, boards: list[dict]) -> None:
    """将已配对开发板列表原子写入 config/paired_boards.json。"""
    with _REGISTRY_LOCK:
        payload = {
            "schema": 1,
            "boards": boards,
        }
        raw = (json.dumps(payload, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
        _atomic_write_bytes(paired_boards_path(root), raw, mode=0o600)


def upsert_paired_board(
    root: str | Path,
    *,
    fingerprint: str,
    key_type: str = "",
    key_base64: str = "",
    hostname: str = "",
    vehicle_id: int | None = None,
    mac: str = "",
    last_ip: str = "",
    ssh_port: int = 22,
    ssh_user: str = "root",
) -> dict:
    """新增或更新一块已配对开发板的主机公钥指纹与元数据。"""
    fp = (fingerprint or "").strip()
    if not fp:
        raise ValueError("主机公钥指纹不能为空")
    norm_mac = normalize_mac(mac)
    clean_host = (hostname or "").strip()
    clean_ip = (last_ip or "").strip()
    clean_user = (ssh_user or "root").strip() or "root"
    port_num = int(ssh_port or 22)
    now_iso = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")

    with _REGISTRY_LOCK:
        boards = load_paired_boards(root)
        match_idx = None
        for idx, item in enumerate(boards):
            if item["fingerprint"] == fp:
                match_idx = idx
                break
        if match_idx is None and norm_mac:
            for idx, item in enumerate(boards):
                if item.get("mac") == norm_mac:
                    match_idx = idx
                    break
        if match_idx is None and clean_host:
            for idx, item in enumerate(boards):
                if item.get("hostname") and item["hostname"].lower() == clean_host.lower():
                    match_idx = idx
                    break

        existing = dict(boards[match_idx]) if match_idx is not None else {}
        merged = {
            "fingerprint": fp,
            "key_type": key_type.strip() or existing.get("key_type", ""),
            "key_base64": key_base64.strip() or existing.get("key_base64", ""),
            "hostname": clean_host or existing.get("hostname", ""),
            "vehicle_id": int(vehicle_id) if vehicle_id is not None else existing.get("vehicle_id"),
            "mac": norm_mac or existing.get("mac", ""),
            "last_ip": clean_ip or existing.get("last_ip", ""),
            "ssh_port": port_num,
            "ssh_user": clean_user,
            "paired_at": now_iso,
        }
        if match_idx is not None:
            boards[match_idx] = merged
        else:
            boards.append(merged)
        save_paired_boards(root, boards)
        return merged


def find_paired_board(
    root: str | Path,
    *,
    fingerprint: str = "",
    mac: str = "",
    hostname: str = "",
    ip: str = "",
) -> dict | None:
    """按指纹、MAC、主机名或上次 IP 查找已配对开发板记录。"""
    boards = load_paired_boards(root)
    fp = (fingerprint or "").strip()
    norm_mac = normalize_mac(mac)
    clean_host = (hostname or "").strip().lower()
    clean_ip = (ip or "").strip()

    if fp:
        for item in boards:
            if item.get("fingerprint") == fp:
                return item
    if norm_mac:
        for item in boards:
            if item.get("mac") == norm_mac:
                return item
    if clean_host:
        for item in boards:
            if item.get("hostname", "").lower() == clean_host:
                return item
    if clean_ip:
        for item in boards:
            if item.get("last_ip") == clean_ip:
                return item
        kh_file = known_hosts_path(root)
        if kh_file.is_file():
            try:
                hk = paramiko.HostKeys(str(kh_file))
                sub = hk.lookup(clean_ip)
                if sub:
                    for key in sub.values():
                        fp_candidate = compute_host_key_fingerprint(key)
                        for item in boards:
                            if item.get("fingerprint") == fp_candidate:
                                return item
            except Exception:
                pass
    return None


def _fingerprints_in_known_hosts(kh_file: Path) -> set[str]:
    if not kh_file.is_file():
        return set()
    try:
        host_keys = paramiko.HostKeys(str(kh_file))
    except Exception:
        return set()
    fps = set()
    for entry in host_keys.values():
        for key in entry.values():
            try:
                fps.add(compute_host_key_fingerprint(key))
            except Exception:
                continue
    return fps


def is_paired_fingerprint(root: str | Path, fingerprint: str) -> bool:
    """检查主机公钥指纹是否属于显式配对登记的 Nano 开发板。"""
    fp = (fingerprint or "").strip()
    if not fp:
        return False
    return any(item.get("fingerprint") == fp for item in load_paired_boards(root))


def is_trusted_fingerprint(root: str | Path, fingerprint: str) -> bool:
    """检查主机公钥指纹是否已受信任（在 paired_boards.json 或 known_hosts 历史记录中出现过）。"""
    fp = (fingerprint or "").strip()
    if not fp:
        return False
    if is_paired_fingerprint(root, fp):
        return True
    return fp in _fingerprints_in_known_hosts(known_hosts_path(root))


def get_client_server_fingerprint(client: paramiko.SSHClient) -> tuple[paramiko.PKey | None, str]:
    """从已连接的 SSHClient 提取远端服务器主机公钥及其 SHA256 指纹；测试桩缺失接口时返回 (None, '')。"""
    transport = client.get_transport() if hasattr(client, "get_transport") else None
    if transport is None:
        return None, ""
    get_srv_key = getattr(transport, "get_remote_server_key", None)
    if not callable(get_srv_key):
        return None, ""
    srv_key = get_srv_key()
    if srv_key is None or not hasattr(srv_key, "asbytes"):
        return None, ""
    return srv_key, compute_host_key_fingerprint(srv_key)


class TrustedAwareHostKeyPolicy(paramiko.MissingHostKeyPolicy):
    """对本地已配对或已授信指纹的新 IP（如 USB 切无线或 DHCP 换地址）自动关联，未知指纹仍交由外层策略确认。"""

    def __init__(
        self,
        root: str | Path,
        delegate: paramiko.MissingHostKeyPolicy | None = None,
        *,
        raw_ip: str = "",
    ):
        self.root = Path(root)
        self.delegate = delegate
        self.raw_ip = (raw_ip or "").strip()

    def missing_host_key(self, client, hostname, key):
        fp = compute_host_key_fingerprint(key)
        if is_trusted_fingerprint(self.root, fp):
            record_known_host_key(self.root, hostname, key, client=client, raw_ip=self.raw_ip)
            return
        if self.delegate is not None:
            self.delegate.missing_host_key(client, hostname, key)
            return
        raise paramiko.SSHException(f"未知的 SSH 主机密钥 ({hostname}: {fp})")


def record_known_host_key(
    root: str | Path,
    hostname_entry: str,
    key: paramiko.PKey,
    *,
    client: paramiko.SSHClient | None = None,
    raw_ip: str = "",
) -> str:
    """线程安全地将服务器主机公钥写入 known_hosts，并在匹配已配对板时同步更新 last_ip。"""
    fp = compute_host_key_fingerprint(key)
    with _REGISTRY_LOCK:
        kh_file = known_hosts_path(root)
        kh_file.parent.mkdir(parents=True, exist_ok=True)
        host_keys = paramiko.HostKeys()
        if kh_file.is_file():
            try:
                host_keys.load(str(kh_file))
            except Exception:
                pass
        if hostname_entry in host_keys:
            del host_keys[hostname_entry]
        host_keys.add(hostname_entry, key.get_name(), key)
        host_keys.save(str(kh_file))
        if client is not None:
            try:
                ck = client.get_host_keys()
                if hostname_entry in ck:
                    del ck[hostname_entry]
                ck.add(hostname_entry, key.get_name(), key)
            except Exception:
                pass
        clean_ip = (raw_ip or "").strip()
        if not clean_ip and hostname_entry:
            if hostname_entry.startswith("[") and "]:" in hostname_entry:
                clean_ip = hostname_entry[1:].split("]:", 1)[0]
            else:
                clean_ip = hostname_entry
        if clean_ip and not clean_ip.startswith(("10.132.85.", "10.132.86.")) and is_paired_fingerprint(root, fp):
            upsert_paired_board(root, fingerprint=fp, last_ip=clean_ip)
        elif clean_ip and is_paired_fingerprint(root, fp):
            existing = find_paired_board(root, fingerprint=fp)
            if existing and not existing.get("last_ip"):
                upsert_paired_board(root, fingerprint=fp, last_ip=clean_ip)
    return fp


def connect_nano_ssh(
    root: str | Path,
    host: str,
    port: int = 22,
    user: str = "root",
    *,
    password: str | None = None,
    password_provider=None,
    missing_host_key_policy: paramiko.MissingHostKeyPolicy | None = None,
    key_only: bool = False,
    timeout: float = 8.0,
    auth_timeout: float = 10.0,
    banner_timeout: float = 10.0,
    keepalive_s: int = 10,
    ssh_client_factory=None,
) -> paramiko.SSHClient:
    """统一建立到 Nano 的 SSH 会话：优先尝试本机 Ed25519 免密登录，未配对时回退密码认证。

    当路由器 DHCP 将某个 IP 重新分配给另一块已配对开发板导致 BadHostKeyException 时，
    若远端公钥指纹在 paired_boards.json 中已登记授信，则自动刷新 known_hosts 并重连。
    """
    clean_host = (host or "").strip()
    if not clean_host:
        raise ValueError("SSH 目标主机地址不能为空")
    port_num = int(port or 22)
    clean_user = (user or "root").strip() or "root"
    factory = ssh_client_factory or paramiko.SSHClient
    kh_file = known_hosts_path(root)
    pkey = load_local_pkey(root, auto_create=False)

    def _build_client() -> paramiko.SSHClient:
        client = factory()
        kh_file.parent.mkdir(parents=True, exist_ok=True)
        if kh_file.is_file() and hasattr(client, "load_host_keys"):
            try:
                client.load_host_keys(str(kh_file))
            except Exception:
                pass
        if hasattr(client, "set_missing_host_key_policy"):
            client.set_missing_host_key_policy(
                TrustedAwareHostKeyPolicy(root, missing_host_key_policy, raw_ip=clean_host)
            )
        return client

    def _attempt(use_pkey: paramiko.PKey | None, pwd: str | None) -> paramiko.SSHClient:
        for attempt_idx in range(2):
            client = _build_client()
            try:
                connect_kwargs = dict(
                    port=port_num,
                    username=clean_user,
                    timeout=timeout,
                    auth_timeout=auth_timeout,
                    banner_timeout=banner_timeout,
                    look_for_keys=False,
                    allow_agent=False,
                )
                if use_pkey is not None:
                    connect_kwargs["pkey"] = use_pkey
                    connect_kwargs["password"] = None
                else:
                    connect_kwargs["password"] = pwd if pwd else None
                client.connect(clean_host, **connect_kwargs)
                transport = client.get_transport() if hasattr(client, "get_transport") else None
                if transport is not None:
                    if keepalive_s and hasattr(transport, "set_keepalive"):
                        transport.set_keepalive(keepalive_s)
                    get_srv_key = getattr(transport, "get_remote_server_key", None)
                    if callable(get_srv_key):
                        srv_key = get_srv_key()
                        if srv_key is not None and hasattr(srv_key, "asbytes"):
                            fp = compute_host_key_fingerprint(srv_key)
                            if is_paired_fingerprint(root, fp):
                                record_known_host_key(
                                    root,
                                    host_entry_name(clean_host, port_num),
                                    srv_key,
                                    client=client,
                                    raw_ip=clean_host,
                                )
                return client
            except paramiko.BadHostKeyException as exc:
                try:
                    client.close()
                except Exception:
                    pass
                got_key = getattr(exc, "key", None) or getattr(exc, "got_key", None)
                if attempt_idx == 0 and got_key is not None:
                    fp = compute_host_key_fingerprint(got_key)
                    if is_trusted_fingerprint(root, fp):
                        record_known_host_key(
                            root,
                            host_entry_name(clean_host, port_num),
                            got_key,
                            raw_ip=clean_host,
                        )
                        continue
                raise
            except Exception:
                try:
                    client.close()
                except Exception:
                    pass
                raise
        raise RuntimeError("SSH 连接重试超限")

    if pkey is not None:
        try:
            return _attempt(pkey, None)
        except paramiko.AuthenticationException:
            if key_only:
                raise

    if key_only:
        raise paramiko.AuthenticationException("本地尚未生成免密私钥或目标开发板未完成配对")

    resolved_pwd = password
    if resolved_pwd is None and callable(password_provider):
        resolved_pwd = password_provider()
    return _attempt(None, resolved_pwd)


def install_authorized_key(client: paramiko.SSHClient, pub_line: str) -> str:
    """幂等向板端当前登录用户的 ~/.ssh/authorized_keys 写入本机 Ed25519 公钥并修正严格权限。"""
    clean_pub = (pub_line or "").strip()
    parts = clean_pub.split()
    if len(parts) < 2:
        raise ValueError("Ed25519 公钥格式无效")
    key_id = f"{parts[0]} {parts[1]}"

    _, out, _ = client.exec_command("sh -c 'pwd'", timeout=6)
    home_dir = out.read().decode("utf-8", "replace").strip() or "/root"
    if not home_dir.startswith("/"):
        home_dir = "/root"
    ssh_dir = f"{home_dir.rstrip('/')}/.ssh"
    auth_file = f"{ssh_dir}/authorized_keys"

    _, prep_out, prep_err = client.exec_command(
        f"chmod go-w {home_dir} 2>/dev/null || true; mkdir -p {ssh_dir} && chmod 700 {ssh_dir}",
        timeout=6,
    )
    if prep_out.channel.recv_exit_status() != 0:
        raise RuntimeError(prep_err.read().decode("utf-8", "replace").strip() or "创建 ~/.ssh 目录失败")

    existing_lines: list[str] = []
    with client.open_sftp() as sftp:
        sftp.get_channel().settimeout(12)
        try:
            with sftp.open(auth_file, "rb") as handle:
                existing_text = handle.read().decode("utf-8", "replace")
                existing_lines = existing_text.splitlines()
        except OSError:
            existing_lines = []

        kept: list[str] = []
        for line in existing_lines:
            stripped = line.strip()
            if not stripped:
                continue
            tokens = stripped.split()
            if len(tokens) >= 2 and f"{tokens[0]} {tokens[1]}" == key_id:
                continue
            kept.append(stripped)
        kept.append(clean_pub)
        new_payload = ("\n".join(kept) + "\n").encode("utf-8")

        tmp_file = f"{auth_file}.tmp"
        with sftp.open(tmp_file, "wb") as handle:
            handle.write(new_payload)
        try:
            sftp.chmod(tmp_file, 0o600)
        except OSError:
            pass

    _, mv_out, mv_err = client.exec_command(
        f"mv {auth_file}.tmp {auth_file} && chmod 600 {auth_file} && sync",
        timeout=6,
    )
    if mv_out.channel.recv_exit_status() != 0:
        raise RuntimeError(mv_err.read().decode("utf-8", "replace").strip() or "写入 authorized_keys 失败")
    return auth_file
