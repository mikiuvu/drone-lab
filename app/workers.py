"""@file workers.py
@brief 飞控串口接收与 Nano SSH 后台操作。
阻塞 I/O 在 run 中执行，记录、状态和错误经信号送到界面；停止使用事件协作退出，资源在 finally 中释放。
"""

import base64
import hashlib
import re
import threading
import time
from pathlib import Path
import paramiko
from PySide6.QtCore import QThread, Signal
from .data import validate_record
from .nano_auth import (
    connect_nano_ssh,
    get_client_server_fingerprint,
    is_paired_fingerprint,
    upsert_paired_board,
)
from .nano_discovery import discover_nano_boards, pair_nano_board
from .nano_wifi import apply_wifi_config, format_wifi_summary, query_wifi_status


class Worker(QThread):
    """@brief 采集线程公共接口。record/message/failure 分别传递记录、状态和错误。
    @note QThread 对象在创建它的线程中，只有 run 在工作线程执行；不要在 run 中直接操作控件。
    """
    record = Signal(dict)  # schema=1 记录；界面槽负责显示及录制。
    message = Signal(str)  # 连接进度或设备诊断，不作为数据帧解析。
    failure = Signal(str)  # 操作失败原因；线程退出另由 QThread.finished 通知。

    def __init__(self):
        """@brief 建立跨线程可见的停止事件，供 I/O 循环检查。
        """
        super().__init__()
        self.stop_event = threading.Event()

    def stop(self):
        """@brief 请求协作停止；返回时线程可能仍在等待 I/O，完成以 finished 信号为准。
        """
        self.stop_event.set()


class FCWorker(Worker):
    """@brief 从 MAVLink 串口接收姿态和心跳，转换为统一记录。
    """
    def __init__(self, device, baud):
        """@param device 串口设备名。
        @param baud 串口波特率。
        """
        super().__init__()
        self.device, self.baud = device, baud

    def run(self):
        """@brief 接收 MAVLink 并发出数据；连接错误转为 failure 信号。
        @note ATTITUDE 的毫秒启动时间转为微秒，欧拉角弧度转为度，角速度保留 MAVLink 的 rad/s。
        """
        from pymavlink import mavutil

        connection = None
        try:
            connection = mavutil.mavlink_connection(
                self.device, baud=self.baud, autoreconnect=False, source_system=254
            )
            self.message.emit(
                "飞控端口已打开；等待 MAVLink 数据。此连接只接收，不发送控制指令。"
            )
            last = time.monotonic()
            while not self.stop_event.is_set():
                # 有限等待让循环能定期检查停止事件，即使串口没有新数据也能退出。
                packet = connection.recv_match(
                    type=["HEARTBEAT", "ATTITUDE"], blocking=True, timeout=0.3
                )
                if packet is None:
                    if time.monotonic() - last > 5:
                        self.message.emit(
                            "5 秒未收到姿态/心跳：检查端口、波特率、MAVLink 输出及 QGC 是否占用串口"
                        )
                        last = time.monotonic()
                    continue
                last = time.monotonic()
                common = dict(
                    schema=1,
                    source="FC_USB",
                    system_id=packet.get_srcSystem(),
                    component_id=packet.get_srcComponent(),
                    host_rx_monotonic_us=int(last * 1e6),
                )
                # 电脑接收时刻和飞控启动时刻属于两个时钟；保留 time_basis，
                # 使后续消费者能辨认时间来源，而不会把两者直接相减。
                if packet.get_type() == "ATTITUDE":
                    import math

                    common.update(
                        type="attitude",
                        source_time_us=int(packet.time_boot_ms) * 1000,
                        time_basis="fc_boot",
                        roll_deg=math.degrees(packet.roll),
                        pitch_deg=math.degrees(packet.pitch),
                        yaw_deg=math.degrees(packet.yaw),
                        rollspeed=packet.rollspeed,
                        pitchspeed=packet.pitchspeed,
                        yawspeed=packet.yawspeed,
                    )
                else:
                    common.update(
                        type="heartbeat",
                        autopilot=packet.autopilot,
                        armed=bool(packet.base_mode & 128),
                    )
                self.record.emit(validate_record(common))
        except Exception as exc:
            self.failure.emit(f"飞控连接失败：{exc}")
        finally:
            if connection:
                connection.close()


class InteractiveHostKey(paramiko.MissingHostKeyPolicy):
    """@brief 将 Paramiko 首次主机密钥确认转交界面。
    @note 工作线程等待事件，界面通过 NanoWorker.answer_key 回答；等待期间仍响应停止请求。
    """
    def __init__(self, owner):
        """@param owner 持有 host_key 信号、确认事件和 known_hosts 路径的 NanoWorker。
        """
        self.owner = owner

    def missing_host_key(self, client, hostname, key):
        """@brief 计算 SHA256 指纹，经确认后保存到项目 known_hosts。
        @param client 当前 SSH 客户端。
        @param hostname 待确认的主机名称。
        @param key 服务器提供的主机公钥。
        @note 拒绝或取消会抛出异常，使连接终止。
        """
        fingerprint = (
            base64.b64encode(hashlib.sha256(key.asbytes()).digest())
            .decode()
            .rstrip("=")
        )
        self.owner.key_decision = None
        # 先清除上一次回答再发信号；事件只承担唤醒，信任决定单独保存。
        self.owner.key_event.clear()
        self.owner.host_key.emit(hostname, "SHA256:" + fingerprint)
        while not self.owner.key_event.wait(0.2):
            if self.owner.stop_event.is_set():
                raise RuntimeError("连接已取消")
        if not self.owner.key_decision:
            raise RuntimeError("未信任该 Nano 主机密钥")
        client.get_host_keys().add(hostname, key.get_name(), key)
        client.save_host_keys(str(self.owner.known_hosts))


class NanoDiscoveryWorker(Worker):
    """@brief 后台执行 USB 虚拟网卡、mDNS、UDP 信标与 ARP+SSH 指纹扫描，不阻塞界面主线程。"""

    discovered = Signal(list)

    def __init__(self, root, timeout_s=1.2, extra_hosts=None, usb_only=False):
        super().__init__()
        self.root = Path(root)
        self.timeout_s = float(timeout_s)
        self.extra_hosts = list(extra_hosts or [])
        self.usb_only = bool(usb_only)

    def run(self):
        try:
            boards = discover_nano_boards(
                self.root,
                timeout_s=self.timeout_s,
                extra_hosts=self.extra_hosts,
                usb_only=self.usb_only,
            )
            self.discovered.emit(boards)
        except Exception as exc:
            self.failure.emit(f"扫描 Nano 失败：{exc}")


class NanoWorker(Worker):
    """@brief 执行 Nano 检查、免密配对和无线配置的 SSH 工作线程。
    @note host_key 请求界面确认；inspected 提供架构、设备列表和无线状态。
    """
    host_key = Signal(str, str)
    inspected = Signal(dict)

    def __init__(self, root, settings, password, action, config=None):
        """@param root 项目目录，提供发现信标和主机密钥文件。
        @param settings host、port、user 连接配置。
        @param password 本次连接密码，连接后及退出时清空线程持有的引用。
        @param action inspect 检查，pair 免密配对，wifi_config 配网。
        @param config 配对或无线网络配置。
        """
        super().__init__()
        self.root = Path(root)
        self.settings, self.password, self.action = settings, password, action
        self.config = config or {}
        self.known_hosts = self.root / "config" / "known_hosts"
        self.key_event = threading.Event()
        self.key_decision = None

    def answer_key(self, decision):
        """@brief 写入界面的信任决定，再唤醒等待密钥确认的工作线程。
        @param decision 是否信任此主机公钥。
        """
        self.key_decision = decision
        self.key_event.set()

    def run(self):
        """@brief 连接 Nano 并执行设备检查、配对或配网。"""
        client = None
        try:
            if self.action not in ("inspect", "pair", "wifi_config"):
                raise ValueError(f"不支持的 Nano 操作：{self.action}")
            host = self.settings["host"].strip()
            port = int(self.settings["port"])
            user = self.settings["user"].strip() or "root"
            pwd = self.password
            self.password = ""
            client = connect_nano_ssh(
                self.root,
                host,
                port=port,
                user=user,
                password=pwd,
                missing_host_key_policy=InteractiveHostKey(self),
                ssh_client_factory=paramiko.SSHClient,
            )
            _, fp = get_client_server_fingerprint(client)
            paired = is_paired_fingerprint(self.root, fp)
            self.message.emit(
                "SSH 连接成功（Ed25519 免密已配对）" if paired else "SSH 连接成功"
            )
            if self.stop_event.is_set():
                return
            _, stdout, _ = client.exec_command(
                "uname -m; cat /etc/os-release; ls /dev/i2c-* /dev/ttyS* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null",
                timeout=8,
            )
            info = stdout.read().decode("utf-8", "replace")
            arch = info.splitlines()[0] if info else ""
            devices = re.findall(r"/dev/(?:i2c-[0-9]+|tty[A-Za-z0-9]+)", info)
            if self.action == "pair":
                veh = int(self.config.get("vehicle", 0))
                install_beacon = bool(self.config.get("install_beacon", True))
                self.message.emit(
                    f"正在向 {user}@{host}:{port} 写入本机 Ed25519 公钥并绑定机号 #{veh}…"
                )
                pair_res = pair_nano_board(
                    client,
                    self.root,
                    host=host,
                    port=port,
                    user=user,
                    vehicle_id=veh,
                    install_beacon=install_beacon,
                    verify_key_login=True,
                )
                beacon_st = pair_res.get("beacon", {})
                beacon_desc = (
                    "开机 UDP 发现信标已部署并启动"
                    if beacon_st.get("running")
                    else (beacon_st.get("reason") or "未启动 UDP 信标")
                )
                self.message.emit(
                    f"免密配对完成：主机名={pair_res['hostname'] or '未知'} · "
                    f"机号=#{pair_res['vehicle_id']} · MAC={pair_res['mac'] or '未知'} · "
                    f"免密回连自检={'通过' if pair_res['key_verified'] else '未验证'} · {beacon_desc}"
                )
                if pair_res["wifi"].get("mode") != "disabled" or pair_res["wifi"].get("interfaces"):
                    self.message.emit(format_wifi_summary(pair_res["wifi"]))
                self.inspected.emit(
                    {
                        "arch": arch,
                        "devices": devices,
                        "wifi": pair_res["wifi"],
                        "paired": True,
                        "fingerprint": pair_res["fingerprint"],
                        "pair_result": pair_res,
                    }
                )
                return
            wifi = query_wifi_status(client)
            self.message.emit(info)
            if wifi.get("mode") != "disabled" or wifi.get("interfaces"):
                self.message.emit(format_wifi_summary(wifi))
            if self.action == "wifi_config":
                w_mode = self.config.get("wifi_mode", "sta")
                w_ssid = self.config.get("wifi_ssid", "")
                w_psk = self.config.get("wifi_psk", "")
                w_prefix = self.config.get("wifi_prefix", "192.168.42")
                self.config["wifi_psk"] = ""
                self.message.emit(f"正在配置 Nano 无线网络 ({w_mode.upper()}: {w_ssid})，请稍候…")
                wifi = apply_wifi_config(client, w_mode, w_ssid, w_psk, ipv4_prefix=w_prefix)
                if paired and fp and wifi.get("wlan_ip"):
                    upsert_paired_board(self.root, fingerprint=fp, last_ip=wifi["wlan_ip"])
                self.message.emit("无线网络配置已生效：\n" + format_wifi_summary(wifi))
                self.inspected.emit(
                    {
                        "arch": arch,
                        "devices": devices,
                        "wifi": wifi,
                        "paired": paired,
                        "fingerprint": fp,
                    }
                )
                return
            self.inspected.emit(
                {
                    "arch": arch,
                    "devices": devices,
                    "wifi": wifi,
                    "paired": paired,
                    "fingerprint": fp,
                }
            )
        except Exception as exc:
            self.failure.emit(f"Nano 操作失败：{exc}")
        finally:
            self.password = ""
            if client is not None:
                client.close()
