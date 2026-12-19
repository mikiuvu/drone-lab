"""@file main.py
@brief Drone Lab 桌面入口与实时采集、录制、回放的界面调度。
通过 python -m app.main 启动。LabWindow 管理数据源状态，后台线程负责 I/O，Qt 主线程负责控件更新。
视觉样式统一由 app.theme 提供，界面不直接写死颜色。
"""

import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import Qt, QTimer, QUrl, QProcess
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QLabel,
    QPushButton,
    QComboBox,
    QSpinBox,
    QDoubleSpinBox,
    QLineEdit,
    QTabWidget,
    QGroupBox,
    QFormLayout,
    QPlainTextEdit,
    QFileDialog,
    QMessageBox,
    QSlider,
    QSizePolicy,
    QScrollArea,
    QFrame,
)
from serial.tools import list_ports

from . import theme
from .data import (
    demonstration,
    validate_record,
    Recorder,
    load_recording,
)
from .widgets import AttitudeView, StatTile
from .nano_auth import find_paired_board, load_paired_boards
from .nano_discovery import format_discovered_board_label
from .workers import FCWorker, NanoDiscoveryWorker, NanoWorker
from .onboard_panel import OnboardPanel
from .simulation_panel import GazeboPanel
from .ui_motion import (
    AnimatedTabBar,
    PulseDot,
    SmoothDrawer,
    apply_pointing_cursors,
    fade_in_widget,
)

ROOT = Path(__file__).resolve().parents[1]


def button(text, fn, variant="", tip=""):
    """@brief 创建统一尺寸按钮并连接 clicked 信号。
    @param text 按钮文字。
    @param fn 点击回调，由 Qt 调度执行。
    @param variant 视觉变体，取 primary、danger、ghost 或空字符串。
    @param tip 悬停提示，可为空。
    @return 已连接信号的 QPushButton。
    """
    result = QPushButton(text)
    result.clicked.connect(fn)
    result.setMinimumHeight(34)
    result.setCursor(Qt.CursorShape.PointingHandCursor)
    if variant:
        result.setProperty("variant", variant)
    if tip:
        result.setToolTip(tip)
    return result


def hint(text):
    """@brief 创建次要说明文字标签。
    @param text 说明文本。
    @return 应用了 hint 角色的 QLabel。
    """
    label = QLabel(text)
    label.setProperty("role", "hint")
    label.setWordWrap(True)
    return label


def note(text):
    """@brief 创建带底色的提示条标签。
    @param text 提示文本。
    @return 应用了 note 角色的 QLabel。
    """
    label = QLabel(text)
    label.setProperty("role", "note")
    label.setWordWrap(True)
    return label


def scrollable(page):
    """@brief 把标签页包进可按需滚动的区域，使主窗口高度不再被内容撑死。
    @param page 页面控件，通常是一个带 QVBoxLayout 的 QWidget。
    @return 承载该页面的 QScrollArea。
    @note 实时页内容的最小高度实测 1239 px、Gazebo 页 1096 px，而常见屏幕可用高度
          只有 1000 px 上下。不套滚动区域时主窗口的最小高度会被内容抬到 1300 px，
          用户既缩不矮窗口，底部控件也被裁在可视区之外。
          widgetResizable 保证窗口足够大时页面仍然铺满视口，只是窗口过小时才出现滚动条。
    """
    area = QScrollArea()
    area.setWidget(page)
    area.setWidgetResizable(True)
    area.setFrameShape(QFrame.Shape.NoFrame)
    area.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
    area.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
    return area


class LabWindow(QMainWindow):
    """@brief 管理采集状态、显示面板与日志生命周期的主窗口。
    @note mode 为 idle/live/demo/replay；workers 保持线程引用直到 finished，避免运行中的线程被回收。
    """
    def __init__(self):
        """@brief 初始化面板和状态，并启动 100 ms 界面定时器。
        @note replay_time 是日志相对秒数，replay_index 指向下一条未播放记录；previous_tick 用于测量真实刷新间隔。
        """
        super().__init__()
        self.setWindowTitle("Drone Lab · DM-FC01 / LicheeRV Nano")
        self.resize(1360, 940)
        # 各标签页都套了滚动区域，窗口最小尺寸由这里显式给出，不再受内容高度牵制。
        self.setMinimumSize(880, 560)
        self.workers = {}  # 数据源名到线程对象；stop 后仍保留，直到 finished 回调清理。
        self.recorder = None
        self.mode = "idle"
        self.demo_sequence = 0
        self.replay = []
        self.replay_index = 0  # 下一条未分发的回放记录下标。
        self.replay_time = 0.0  # 相对首帧的播放时间，单位 s。
        self.replay_playing = False
        self.previous_tick = time.monotonic()
        self.attitude_time = None
        self.build_process = None
        self._close_pending = False
        self._close_timer = QTimer(self)
        self._close_timer.setSingleShot(True)
        self._close_timer.timeout.connect(self.close)
        self.dark = self._system_dark()
        self.tabs = QTabWidget()
        self.tab_bar = AnimatedTabBar(self.tabs)
        self.tabs.setTabBar(self.tab_bar)
        self.setCentralWidget(self.tabs)

        corner = QWidget()
        corner_layout = QHBoxLayout(corner)
        corner_layout.setContentsMargins(0, 2, 8, 2)
        corner_layout.setSpacing(6)
        self.theme_button = button("🌙 深色外观", self.toggle_theme, "ghost", "切换深浅外观并保存偏好")
        self.theme_button.setMinimumHeight(26)
        corner_layout.addWidget(self.theme_button)
        self.tabs.setCornerWidget(corner, Qt.Corner.TopRightCorner)

        nano_page = self.make_nano()
        self.onboard_panel = OnboardPanel(
            ROOT,
            lambda: (self.settings(), self.nano_password.text()),
            target_setter=self.apply_discovered_board,
            scan_requester=self.discover_nanos,
        )
        self.onboard_panel.set_attitude_widget(self.make_live())
        self.onboard_panel.set_replay_bar_widget(self.make_replay())
        self.gazebo_panel = GazeboPanel(ROOT)

        self.tabs.addTab(self.onboard_panel, "真机调试")
        self.tabs.addTab(self.gazebo_panel, "多机仿真")
        self.tabs.addTab(scrollable(nano_page), "设备与配网")
        self.tabs.addTab(scrollable(self.make_tools()), "软件工具")
        self.tabs.currentChanged.connect(self._on_tab_changed)
        apply_pointing_cursors(self)

        self.load_settings()
        self.seed_paired_boards_combo()
        self.refresh_pair_status()
        self.apply_theme(self.dark)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)
        self.refresh_ports()

    def _on_tab_changed(self, index):
        page = self.tabs.widget(index)
        if page is not None:
            fade_in_widget(page, duration_ms=145, start_opacity=0.86)

    def _sync_mode_dot(self):
        if not hasattr(self, "mode_dot"):
            return
        if self.recorder is not None:
            self.mode_dot.set_state("danger", True)
        elif self.mode == "live":
            self.mode_dot.set_state("ok", True)
        elif self.mode == "demo":
            self.mode_dot.set_state("accent", True)
        elif self.mode == "replay":
            self.mode_dot.set_state("accent", bool(self.replay_playing))
        else:
            self.mode_dot.set_state("muted", False)

    @staticmethod
    def _system_dark():
        """@return 系统当前是否使用深色外观；无法判断时返回 False。"""
        try:
            from PySide6.QtGui import QGuiApplication

            return (
                QGuiApplication.styleHints().colorScheme()
                == Qt.ColorScheme.Dark
            )
        except Exception:
            return False

    def apply_theme(self, dark):
        """@brief 切换深浅主题并同步到自绘控件与子面板。
        @param dark 为真表示使用深色主题。
        @note 自绘控件不读取样式表，必须显式通知后重绘。
        """
        self.dark = dark
        app = QApplication.instance()
        if app is not None:
            theme.apply_theme(app, dark)
        self.attitude.set_theme(dark)
        if hasattr(self, "tab_bar"):
            self.tab_bar.set_theme(dark)
        for dot in (
            getattr(self, "mode_dot", None),
            getattr(self, "pair_dot", None),
        ):
            if dot is not None:
                dot.set_theme(dark)
        for panel in (
            getattr(self, "gazebo_panel", None),
            getattr(self, "onboard_panel", None),
        ):
            if hasattr(panel, "set_theme"):
                panel.set_theme(dark)
        if hasattr(self, "theme_button"):
            self.theme_button.setText("☀ 浅色外观" if dark else "🌙 深色外观")

    def toggle_theme(self):
        """@brief 在深浅主题之间切换并写入本地配置。"""
        self.apply_theme(not self.dark)
        self.save_settings(silent=True)

    def make_live(self):
        """@brief 建立飞控直连与实时姿态视图。"""
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.setContentsMargins(8, 6, 8, 8)
        outer.setSpacing(8)

        header = QHBoxLayout()
        header.setSpacing(6)
        self.mode_dot = PulseDot("muted", False)
        header.addWidget(self.mode_dot)
        self.mode_label = QLabel("未连接 · 等待选择数据源")
        self.mode_label.setProperty("role", "hint")
        header.addWidget(self.mode_label)
        header.addStretch()
        self.demo_button = button(
            "▶ 演示", self.start_demo, "primary", "用合成数据预览飞控姿态"
        )
        self.demo_button.setMinimumHeight(28)
        header.addWidget(self.demo_button)
        stop_btn = button("停止", self.stop_sources)
        stop_btn.setMinimumHeight(28)
        header.addWidget(stop_btn)
        self.record_button = button("● 录制", self.toggle_record)
        self.record_button.setMinimumHeight(28)
        header.addWidget(self.record_button)
        outer.addLayout(header)

        source_row = QHBoxLayout()
        source_row.setSpacing(6)
        source_row.addWidget(QLabel("飞控串口"))
        self.fc_port = QComboBox()
        self.fc_port.setEditable(True)
        self.fc_port.setMinimumWidth(140)
        self.fc_port.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        source_row.addWidget(self.fc_port, 1)
        refresh_btn = button("刷新", self.refresh_ports)
        refresh_btn.setMinimumHeight(28)
        source_row.addWidget(refresh_btn)
        self.fc_baud = QComboBox()
        self.fc_baud.addItems(["115200", "57600", "230400", "460800", "921600"])
        source_row.addWidget(self.fc_baud)
        fc_btn = button("直连飞控", self.start_fc, "primary", "串口仅允许单个软件占用，QGC 连接时请先断开")
        fc_btn.setMinimumHeight(28)
        source_row.addWidget(fc_btn)
        outer.addLayout(source_row)

        attitude_box = QGroupBox("飞控姿态")
        attitude_layout = QVBoxLayout(attitude_box)
        attitude_layout.setContentsMargins(10, 10, 10, 10)
        attitude_layout.setSpacing(6)
        self.attitude = AttitudeView()
        self.attitude.setMinimumHeight(140)
        attitude_layout.addWidget(self.attitude, 1)
        angles = QHBoxLayout()
        angles.setSpacing(6)
        self.angle_tiles = {
            "roll": StatTile("横滚 Roll", "°"),
            "pitch": StatTile("俯仰 Pitch", "°"),
            "yaw": StatTile("航向 Yaw", "°"),
        }
        for tile in self.angle_tiles.values():
            angles.addWidget(tile, 1)
        attitude_layout.addLayout(angles)
        self.heartbeat = StatTile("飞控心跳", "")
        self.heartbeat.setToolTip("显示系统编号与解锁状态；未收到心跳时保持占位符。")
        attitude_layout.addWidget(self.heartbeat)
        self.attitude_status = QLabel("等待数据")
        self.attitude_status.setProperty("role", "hint")
        attitude_layout.addWidget(self.attitude_status)
        outer.addWidget(attitude_box, 1)

        option_row = QHBoxLayout()
        option_row.addStretch()
        live_log_btn = QPushButton("事件日志")
        live_log_btn.setCheckable(True)
        live_log_btn.setMinimumHeight(26)
        option_row.addWidget(live_log_btn)
        outer.addLayout(option_row)

        self.events = QPlainTextEdit()
        self.events.setReadOnly(True)
        self.events.setMinimumHeight(72)
        self.events.setMaximumHeight(120)
        self.events.document().setMaximumBlockCount(500)
        self.events.hide()
        self.events_drawer = SmoothDrawer(self.events, max_height=120)
        live_log_btn.toggled.connect(self.events_drawer.set_open)
        outer.addWidget(self.events)
        return scrollable(page)

    def make_nano(self):
        """@brief 建立 Nano 的 SSH 连接、配对和无线网络配置表单。"""
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.setContentsMargins(18, 16, 18, 16)
        outer.setSpacing(14)
        title = QLabel("Nano 连接与配网")
        title.setProperty("role", "pageTitle")
        outer.addWidget(title)
        outer.addWidget(
            note(
                "新板子插上 USB 或连入局域网后，点击“扫描在线 Nano”或“识别 USB 直连”即可自动获取 IP。"
            )
        )

        connection = QGroupBox("SSH 连接")
        form = QFormLayout(connection)
        form.setContentsMargins(16, 14, 16, 16)
        form.setSpacing(10)
        form.setLabelAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.ExpandingFieldsGrow)
        self.nano_host = QLineEdit()
        self.nano_host.setPlaceholderText("Nano 的实际 IP 地址")
        self.nano_port = QSpinBox()
        self.nano_port.setRange(1, 65535)
        self.nano_port.setValue(22)
        self.nano_user = QLineEdit("root")
        self.nano_password = QLineEdit()
        self.nano_password.setEchoMode(QLineEdit.EchoMode.Password)
        self.nano_password.setPlaceholderText("已配对免密可留空；首次连接填板端密码")
        self.nano_host.textChanged.connect(self.refresh_pair_status)
        form.addRow("地址", self.nano_host)
        form.addRow("SSH 端口", self.nano_port)
        form.addRow("用户名", self.nano_user)
        form.addRow("密码", self.nano_password)
        self.nano_vehicle = QSpinBox()
        self.nano_vehicle.setRange(0, 245)
        self.nano_vehicle.setToolTip("配对时绑定到局域网发现信标的无人机编号。")
        form.addRow("无人机编号", self.nano_vehicle)
        pair_row = QHBoxLayout()
        pair_row.setSpacing(8)
        self.pair_btn = button(
            "🔑 一键免密配对 + 安装信标",
            self.pair_nano,
            "primary",
            "写入本机 Ed25519 公钥、登记开发板主机指纹与机号，并部署开机自启局域网发现信标（后续无线连接免输密码）",
        )
        pair_row.addWidget(self.pair_btn)
        form.addRow("免密配对", pair_row)
        self.pair_status_label = QLabel("免密状态：尚未配对开发板")
        self.pair_status_label.setProperty("role", "hint")
        self.pair_status_label.setWordWrap(True)
        pair_status_row = QHBoxLayout()
        pair_status_row.setContentsMargins(0, 0, 0, 0)
        pair_status_row.setSpacing(6)
        self.pair_dot = PulseDot("muted", False)
        pair_status_row.addWidget(self.pair_dot, 0, Qt.AlignmentFlag.AlignVCenter)
        pair_status_row.addWidget(self.pair_status_label, 1)
        form.addRow(pair_status_row)
        outer.addWidget(connection)

        row = QHBoxLayout()
        row.setSpacing(10)
        row.addWidget(button("检查 Nano 与设备列表", lambda: self.start_nano("inspect")))
        row.addWidget(button("保存连接配置", self.save_settings))
        row.addStretch()
        row.addWidget(button("停止操作", lambda: self.stop_worker("nano")))
        outer.addLayout(row)
        wifi_box = QGroupBox("无线 Wi-Fi 配网与连接切换（上机飞行免 USB 线）")
        wifi_layout = QVBoxLayout(wifi_box)
        wifi_layout.setContentsMargins(16, 12, 16, 12)
        wifi_layout.setSpacing(8)
        self.detected_wlan_ip = ""

        discover_row = QHBoxLayout()
        discover_row.setSpacing(8)
        self.discover_btn = button(
            "🔍 扫描在线 Nano（USB / 局域网）",
            self.discover_nanos,
            "primary",
            "自动识别 USB 虚拟网卡新板（10.x.y.1）、mDNS 与局域网在线 Nano 开发板",
        )
        discover_row.addWidget(self.discover_btn)
        self.discovered_combo = QComboBox()
        self.discovered_combo.setMinimumWidth(280)
        discover_row.addWidget(self.discovered_combo, 1)
        self.apply_discovered_btn = button(
            "填入选中开发板",
            self.use_selected_discovered_board,
        )
        self.apply_discovered_btn.setEnabled(False)
        discover_row.addWidget(self.apply_discovered_btn)
        wifi_layout.addLayout(discover_row)

        wifi_top = QHBoxLayout()
        wifi_top.setSpacing(8)
        self.wifi_status_label = QLabel("无线状态：点击上方“检查 Nano 与设备列表”读取板载 wlan0 地址与信号")
        self.wifi_status_label.setProperty("role", "hint")
        wifi_top.addWidget(self.wifi_status_label, 1)
        self.use_wifi_ip_btn = button("填入检测到的 wlan0 IP", self.use_detected_wifi_ip)
        self.use_wifi_ip_btn.setEnabled(False)
        wifi_top.addWidget(self.use_wifi_ip_btn)
        self.detect_usb_btn = button(
            "🔌 识别 USB 直连 Nano",
            self.detect_usb_nano,
            "",
            "自动识别已插入 USB 的 Nano 虚拟网卡（RNDIS / CDC-NCM）真实 IP 并填入地址框",
        )
        wifi_top.addWidget(self.detect_usb_btn)
        wifi_layout.addLayout(wifi_top)

        wifi_row = QHBoxLayout()
        wifi_row.setSpacing(8)
        wifi_row.addWidget(QLabel("无线模式"))
        self.wifi_mode = QComboBox()
        self.wifi_mode.addItem("STA 模式（连路由器 / 手机热点）", "sta")
        self.wifi_mode.addItem("AP 模式（Nano 自发热点，固定 .1）", "ap")
        wifi_row.addWidget(self.wifi_mode)
        wifi_row.addWidget(QLabel("Wi-Fi 名称"))
        self.wifi_ssid = QLineEdit()
        self.wifi_ssid.setPlaceholderText("路由器/热点 SSID（例如实验室 5G 路由）")
        wifi_row.addWidget(self.wifi_ssid, 1)
        wifi_row.addWidget(QLabel("Wi-Fi 密码"))
        self.wifi_psk = QLineEdit()
        self.wifi_psk.setEchoMode(QLineEdit.EchoMode.Password)
        self.wifi_psk.setPlaceholderText("8–63 位 WPA2 密码（不落盘）")
        wifi_row.addWidget(self.wifi_psk, 1)
        wifi_row.addWidget(QLabel("AP 网段"))
        self.wifi_prefix = QLineEdit("192.168.42")
        self.wifi_prefix.setMaximumWidth(105)
        self.wifi_prefix.setToolTip("仅 AP 自发热点模式使用；例如 192.168.42 代表板端固定 IP 为 192.168.42.1")
        wifi_row.addWidget(self.wifi_prefix)
        wifi_row.addWidget(button("写入板端无线配置并生效", self.apply_nano_wifi, "primary"))
        wifi_layout.addLayout(wifi_row)
        outer.addWidget(wifi_box)

        outer.addWidget(
            note(
                "若公共 Wi-Fi 启用了客户端隔离，请将电脑与 Nano 接入同一台实验室路由器，或让电脑连接 Nano 的 AP 热点。"
            )
        )
        self.nano_events = QPlainTextEdit()
        self.nano_events.setReadOnly(True)
        self.nano_events.document().setMaximumBlockCount(1000)
        outer.addWidget(self.nano_events, 1)
        return page

    def make_replay(self):
        """@brief 建立姿态日志回放条与定位/视觉日志入口。
        """
        bar = QFrame()
        outer = QVBoxLayout(bar)
        outer.setContentsMargins(6, 4, 6, 4)
        outer.setSpacing(6)

        row = QHBoxLayout()
        row.setSpacing(6)
        open_btn = button("打开姿态日志", self.choose_replay, "primary", "打开 JSONL 姿态日志（最大 128 MB）")
        open_btn.setMinimumHeight(28)
        row.addWidget(open_btn)
        onboard_log_btn = button(
            "打开定位/视觉日志",
            self.onboard_panel.load_jsonl_file,
            "",
            "加载真机主控 JSONL 日志到场地与视觉画布",
        )
        onboard_log_btn.setMinimumHeight(28)
        row.addWidget(onboard_log_btn)
        self.play_button = button("▶ 播放 / 暂停", self.play_pause)
        self.play_button.setMinimumHeight(28)
        row.addWidget(self.play_button)
        self.speed = QDoubleSpinBox()
        self.speed.setRange(0.1, 4)
        self.speed.setSingleStep(0.25)
        self.speed.setValue(1)
        self.speed.setSuffix(" ×")
        row.addWidget(self.speed)
        details_btn = QPushButton("详情")
        details_btn.setCheckable(True)
        details_btn.setMinimumHeight(28)
        row.addWidget(details_btn)
        row.addStretch()
        self.replay_label = QLabel("尚未选择日志")
        self.replay_label.setProperty("role", "hint")
        row.addWidget(self.replay_label)
        outer.addLayout(row)

        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 1000)
        self.slider.sliderReleased.connect(self.seek)
        outer.addWidget(self.slider)

        details = QWidget()
        details_layout = QVBoxLayout(details)
        details_layout.setContentsMargins(0, 2, 0, 0)
        details_layout.setSpacing(6)
        tiles = QHBoxLayout()
        tiles.setSpacing(8)
        self.replay_tiles = {
            "records": StatTile("记录条数", "条"),
            "duration": StatTile("日志时长", "s"),
            "sources": StatTile("数据来源", ""),
        }
        for tile in self.replay_tiles.values():
            tiles.addWidget(tile, 1)
        details_layout.addLayout(tiles)
        self.replay_info = QPlainTextEdit()
        self.replay_info.setReadOnly(True)
        self.replay_info.setMaximumHeight(96)
        self.replay_info.setPlaceholderText("选择日志后在此显示文件概况。")
        details_layout.addWidget(self.replay_info)
        details.hide()
        self.replay_details_drawer = SmoothDrawer(details, max_height=220)
        details_btn.toggled.connect(self.replay_details_drawer.set_open)
        outer.addWidget(details)
        return bar

    def make_tools(self):
        """@brief 建立外部工具入口和异步编译输出区域。
        """
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.setContentsMargins(18, 16, 18, 16)
        outer.setSpacing(14)
        title = QLabel("软件工具")
        title.setProperty("role", "pageTitle")
        outer.addWidget(title)
        outer.addWidget(
            note(
                "图形程序启动后独立运行。Rufus 会打开写卡界面，必须由你核对目标 TF 卡后点击开始。"
            )
        )
        entries = [
            ("QGroundControl · 飞控配置", lambda: self.launch_qgc()),
            ("MobaXterm · 远程终端与文件", lambda: self.launch_moba()),
            ("Rufus · TF 卡镜像写入", lambda: self.launch_rufus()),
            ("打开官方镜像文件夹", lambda: self.open_path(ROOT / "images")),
            ("打开飞控固件文件夹", lambda: self.open_path(ROOT / "firmware")),
            ("VS Code · 编辑项目", lambda: self.launch_code()),
            ("打开日志文件夹", lambda: self.open_path(ROOT / "logs")),
            ("打开飞控使用手册", lambda: self.open_path(ROOT / "docs" / "DM-FC01-V1.1.pdf")),
        ]
        tools_box = QGroupBox("外部程序与目录")
        tools = QGridLayout(tools_box)
        tools.setContentsMargins(16, 14, 16, 16)
        tools.setSpacing(10)
        for i, (text, fn) in enumerate(entries):
            tools.addWidget(button(text, fn), i // 2, i % 2)
        outer.addWidget(tools_box)

        build_box = QGroupBox("维护操作")
        build_row = QHBoxLayout(build_box)
        build_row.setContentsMargins(16, 14, 16, 16)
        build_row.setSpacing(10)
        build_row.addWidget(button("重新编译发现信标 (drone-beacon)", self.build_nano))
        build_row.addStretch()
        build_row.addWidget(hint("编译输出见下方日志；外观主题可在窗口右上角一键切换"))
        outer.addWidget(build_box)

        self.tool_log = QPlainTextEdit()
        self.tool_log.setReadOnly(True)
        self.tool_log.setPlaceholderText("编译输出会显示在这里。")
        outer.addWidget(self.tool_log, 1)
        return page

    def log(self, text, source="live"):
        """@brief 按来源写入日志框，并短暂显示在状态栏。
        @param text 待显示的状态文本。
        @param source nano 写 Nano 操作日志；其他来源写实时事件日志。
        """
        line = f"[{datetime.now():%H:%M:%S}] {text}"
        target = self.nano_events if source == "nano" else self.events
        target.appendPlainText(line)
        self.statusBar().showMessage(str(text).partition("\n")[0], 8000)

    def error(self, text, source="live"):
        """@brief 记录错误并在主线程显示警告对话框。
        """
        self.log(text, source)
        QMessageBox.warning(self, "操作未完成", text)

    def refresh_ports(self):
        """@brief 枚举电脑串口；显示说明文字，设备名保存在选项数据中。
        """
        value = self.fc_port.currentData() or self.fc_port.currentText()
        self.fc_port.clear()
        for port in list_ports.comports():
            self.fc_port.addItem(f"{port.device} — {port.description}", port.device)
        if value:
            self.fc_port.setCurrentText(value)

    def reset_views(self):
        """@brief 在切换数据源时清除姿态与心跳。
        """
        self.attitude.angles = None
        self.attitude.update()
        self.attitude_time = None
        for tile in self.angle_tiles.values():
            tile.set_value(None)
        self.attitude_status.setText("等待数据")
        self.attitude_status.setProperty("tone", "")
        self.attitude_status.style().unpolish(self.attitude_status)
        self.attitude_status.style().polish(self.attitude_status)
        self.heartbeat.set_value(None)

    def start_demo(self):
        """@brief 开始合成姿态演示并重置显示时间轴。
        """
        if "fc" in self.workers:
            self.error("请先断开飞控串口，再开始演示。")
            return
        self.stop_record()
        self.mode = "demo"
        self.demo_sequence = 0
        self.demo_start = time.monotonic()
        self.replay_playing = False
        self.reset_views()
        self.mode_label.setText("演示模式 · 合成数据")
        self._sync_mode_dot()
        self.tabs.setCurrentWidget(self.onboard_panel)
        self.onboard_panel.select_left_view(1)

    def start_fc(self):
        """@brief 通过电脑串口连接飞控。
        """
        if "fc" in self.workers:
            return
        device = self.fc_port.currentData() or self.fc_port.currentText().strip()
        if not device:
            self.error("未发现串口。请连接飞控 USB，再刷新串口。")
            return
        if self.mode != "live":
            self.stop_record()
            self.reset_views()
        self.mode = "live"
        self.replay_playing = False
        self.mode_label.setText("飞控直连")
        self._sync_mode_dot()
        self.attach_worker("fc", FCWorker(device, int(self.fc_baud.currentText())))
        self.tabs.setCurrentWidget(self.onboard_panel)
        self.onboard_panel.select_left_view(1)

    def settings(self):
        """@return SSH 地址、端口和用户名组成的字典，不包含密码。
        """
        return dict(
            host=self.nano_host.text(),
            port=self.nano_port.value(),
            user=self.nano_user.text(),
        )

    def start_nano(self, action):
        """@brief 校验连接设置并启动指定 Nano 操作。
        @param action Nano 设备检查操作。
        @note 首次密钥确认在界面弹窗中完成，再通过事件通知后台线程继续。
        """
        if "nano" in self.workers:
            return
        if not self.nano_host.text().strip():
            self.error("请填写 Nano 的实际 IP 地址。", "nano")
            return
        worker = NanoWorker(ROOT, self.settings(), self.nano_password.text(), action)
        worker.host_key.connect(
            lambda host, key, w=worker: w.answer_key(
                QMessageBox.question(
                    self,
                    "首次连接 Nano",
                    f"主机：{host}\n密钥指纹：{key}\n请核对这是你的设备。是否信任并保存此密钥？",
                )
                == QMessageBox.StandardButton.Yes
            )
        )
        worker.inspected.connect(self.nano_inspected)
        self.attach_worker("nano", worker)
        self.save_settings(silent=True)

    def pair_nano(self):
        """@brief 执行一键 SSH Ed25519 免密配对并向开发板安装开机自启局域网发现信标。"""
        if "nano" in self.workers:
            return
        if not self.nano_host.text().strip():
            self.error("请先填写 Nano 地址，或点击“识别 USB 直连 Nano” / “扫描在线 Nano”自动获取。", "nano")
            return
        cfg = {"vehicle": self.nano_vehicle.value(), "install_beacon": True}
        worker = NanoWorker(
            ROOT, self.settings(), self.nano_password.text(), "pair", cfg
        )
        worker.host_key.connect(
            lambda host, key, w=worker: w.answer_key(
                QMessageBox.question(
                    self,
                    "首次连接 Nano",
                    f"主机：{host}\n密钥指纹：{key}\n请核对这是你的设备。是否信任并保存此密钥？",
                )
                == QMessageBox.StandardButton.Yes
            )
        )
        worker.inspected.connect(self.nano_inspected)
        self.attach_worker("nano", worker)
        self.save_settings(silent=True)

    def seed_paired_boards_combo(self):
        """@brief 启动时从本地 paired_boards.json 预填历史配对开发板列表。"""
        boards = load_paired_boards(ROOT)
        self.discovered_combo.clear()
        if not boards:
            self.discovered_combo.addItem("点击左侧“扫描在线 Nano”自动识别 USB 或局域网开发板", None)
            self.apply_discovered_btn.setEnabled(False)
            return
        for b in boards:
            ip = b.get("last_ip", "")
            if not ip:
                continue
            entry = {
                "ip": ip,
                "wlan_ip": ip,
                "usb_ip": "",
                "hostname": b.get("hostname", ""),
                "vehicle_id": b.get("vehicle_id"),
                "mac": b.get("mac", ""),
                "ssh_port": b.get("ssh_port", 22),
                "ssh_user": b.get("ssh_user", "root"),
                "paired": True,
                "fingerprint": b.get("fingerprint", ""),
                "via": "历史配对",
            }
            entry["display_label"] = format_discovered_board_label(entry)
            self.discovered_combo.addItem(entry["display_label"], entry)
        self.apply_discovered_btn.setEnabled(
            self.discovered_combo.count() > 0 and self.discovered_combo.itemData(0) is not None
        )

    def refresh_pair_status(self):
        """@brief 根据当前地址与本地配对库刷新免密状态标签，并同步真机面板显示。"""
        boards = load_paired_boards(ROOT)
        host = self.nano_host.text().strip()
        matched = find_paired_board(ROOT, ip=host) if host else None
        if matched:
            vid = matched.get("vehicle_id")
            veh_str = f"机号 #{vid} · " if vid is not None else ""
            h_name = matched.get("hostname") or "Nano"
            self.pair_status_label.setText(
                f"已免密配对：{veh_str}{h_name}（密码框留空即可直连；共配对 {len(boards)} 块）"
            )
            if hasattr(self, "pair_dot") and "discover" not in self.workers:
                self.pair_dot.set_state("ok", False)
        elif boards:
            self.pair_status_label.setText(
                f"本地已配对 {len(boards)} 块开发板（已配对板换新 IP 时自动识别免密登录）"
            )
            if hasattr(self, "pair_dot") and "discover" not in self.workers:
                self.pair_dot.set_state("accent", False)
        else:
            self.pair_status_label.setText(
                "尚未配对：首次输入密码点击“一键免密配对”，后续无线调试免输密码"
            )
            if hasattr(self, "pair_dot") and "discover" not in self.workers:
                self.pair_dot.set_state("muted", False)
        if hasattr(self, "onboard_panel") and self.onboard_panel is not None:
            self.onboard_panel.refresh_target_summary()

    def discover_nanos(self):
        """@brief 启动后台多通道发现线程（USB 虚拟网卡 + mDNS + UDP 信标），刷新开发板下拉框。"""
        if "discover" in self.workers:
            return
        extra = [self.nano_host.text().strip()] if self.nano_host.text().strip() else []
        self.discover_btn.setEnabled(False)
        self.discover_btn.setText("扫描中…")
        if hasattr(self, "pair_dot"):
            self.pair_dot.set_state("accent", True)
        if hasattr(self, "detect_usb_btn"):
            self.detect_usb_btn.setEnabled(False)
        if hasattr(self, "onboard_panel") and self.onboard_panel is not None:
            self.onboard_panel.scan_btn.setEnabled(False)
            self.onboard_panel.scan_btn.setText("扫描中…")
        worker = NanoDiscoveryWorker(ROOT, timeout_s=1.2, extra_hosts=extra)

        def _on_discovered(boards):
            self.discovered_combo.clear()
            if hasattr(self, "onboard_panel") and self.onboard_panel is not None:
                self.onboard_panel.set_discovered_boards(boards)
            if not boards:
                self.discovered_combo.addItem("未发现在线 Nano（请检查 USB 连接、供电与局域网网段）", None)
                self.apply_discovered_btn.setEnabled(False)
                self.log("未扫描到在线 Nano 开发板。", "nano")
                return
            for item in boards:
                self.discovered_combo.addItem(item["display_label"], item)
            self.apply_discovered_btn.setEnabled(True)
            self.log(
                f"扫描发现 {len(boards)} 个可达 Nano 端点；首选：{boards[0]['display_label']}",
                "nano",
            )
            if not self.nano_host.text().strip():
                self.apply_discovered_board(boards[0])

        worker.discovered.connect(_on_discovered)

        def _restore_scan_buttons():
            self.discover_btn.setEnabled(True)
            self.discover_btn.setText("🔍 扫描在线 Nano（USB / 局域网）")
            if hasattr(self, "detect_usb_btn"):
                self.detect_usb_btn.setEnabled(True)
            if hasattr(self, "onboard_panel") and self.onboard_panel is not None:
                self.onboard_panel.scan_btn.setEnabled(True)
                self.onboard_panel.scan_btn.setText("🔍 扫描在线 Nano")
            self.refresh_pair_status()

        worker.finished.connect(_restore_scan_buttons)
        self.attach_worker("discover", worker)

    def detect_usb_nano(self):
        """@brief 仅探测已通过 USB 虚拟网卡直连本机的 Nano，识别到真实 10.x.y.1 后直接填入地址框。"""
        if "discover" in self.workers:
            return
        self.discover_btn.setEnabled(False)
        self.detect_usb_btn.setEnabled(False)
        self.detect_usb_btn.setText("识别中…")
        if hasattr(self, "pair_dot"):
            self.pair_dot.set_state("accent", True)
        worker = NanoDiscoveryWorker(ROOT, timeout_s=1.0, usb_only=True)

        def _on_usb_found(boards):
            if not boards:
                self.log("未检测到 USB 直连的 Nano（请确认 Type-C 数据线已插好且板端已启动完成）。", "nano")
                return
            self.discovered_combo.clear()
            for item in boards:
                self.discovered_combo.addItem(item["display_label"], item)
            self.apply_discovered_btn.setEnabled(True)
            if hasattr(self, "onboard_panel") and self.onboard_panel is not None:
                self.onboard_panel.set_discovered_boards(boards)
            self.apply_discovered_board(boards[0])

        def _restore():
            self.discover_btn.setEnabled(True)
            self.detect_usb_btn.setEnabled(True)
            self.detect_usb_btn.setText("🔌 识别 USB 直连 Nano")
            self.refresh_pair_status()

        worker.discovered.connect(_on_usb_found)
        worker.finished.connect(_restore)
        self.attach_worker("discover", worker)

    def apply_discovered_board(self, item):
        """@brief 将选中开发板的 IP、端口、用户名与无人机编号同步写入连接表单并保存。"""
        if not isinstance(item, dict) or not item.get("ip"):
            return
        self.nano_host.setText(str(item["ip"]).strip())
        self.nano_port.setValue(int(item.get("ssh_port") or 22))
        self.nano_user.setText(str(item.get("ssh_user") or "root").strip() or "root")
        if item.get("vehicle_id") is not None:
            self.nano_vehicle.setValue(int(item["vehicle_id"]))
        self.save_settings(silent=True)
        self.refresh_pair_status()
        self.log(f"已填入开发板连接信息：{item.get('display_label') or item['ip']}", "nano")

    def use_selected_discovered_board(self):
        """@brief 将下拉框当前选中的开发板填入 SSH 连接框。"""
        data = self.discovered_combo.currentData()
        if data:
            self.apply_discovered_board(data)

    def nano_inspected(self, info):
        """@brief 更新 Nano 无线状态和配对信息。
        @param info 后台 inspected 信号提供的设备信息。
        """
        wifi = info.get("wifi") or {}
        wlan_ip = wifi.get("wlan_ip", "")
        self.detected_wlan_ip = wlan_ip
        self.use_wifi_ip_btn.setEnabled(bool(wlan_ip))
        if wifi:
            mode = wifi.get("mode", "disabled").upper()
            ssid = wifi.get("ssid") or "未关联"
            sig = f" · {wifi['signal_dbm']} dBm" if wifi.get("signal_dbm") is not None else ""
            self.wifi_status_label.setText(
                f"无线状态：{mode} · SSID={ssid}{sig} · wlan0={wlan_ip or '无 IPv4'}"
            )
            if wifi.get("ssid") and not self.wifi_ssid.text().strip():
                self.wifi_ssid.setText(wifi["ssid"])
        if info.get("pair_result"):
            self.nano_password.clear()
            self.seed_paired_boards_combo()
            if hasattr(self, "onboard_panel") and self.onboard_panel is not None:
                self.onboard_panel._seed_paired_targets()
        self.refresh_pair_status()

    def use_detected_wifi_ip(self):
        """@brief 将最近检测到的板载 wlan0 IPv4 填入 SSH 连接地址框。"""
        if self.detected_wlan_ip:
            self.nano_host.setText(self.detected_wlan_ip)
            self.log(f"已切换 SSH 目标地址为无线 IP：{self.detected_wlan_ip}", "nano")

    def apply_nano_wifi(self):
        """@brief 通过当前连接向板端写入 STA/AP 无线配置并热重启无线服务。"""
        if "nano" in self.workers:
            return
        if not self.nano_host.text().strip():
            self.error("请先填写 Nano 地址，或点击“识别 USB 直连 Nano”自动识别。", "nano")
            return
        from .nano_wifi import validate_wifi_params

        mode = self.wifi_mode.currentData()
        ssid = self.wifi_ssid.text().strip()
        psk = self.wifi_psk.text()
        prefix = self.wifi_prefix.text().strip() or "192.168.42"
        try:
            validate_wifi_params(mode, ssid, psk, prefix)
        except ValueError as exc:
            self.error(str(exc), "nano")
            return
        cfg = {
            "wifi_mode": mode,
            "wifi_ssid": ssid,
            "wifi_psk": psk,
            "wifi_prefix": prefix,
        }
        worker = NanoWorker(
            ROOT, self.settings(), self.nano_password.text(), "wifi_config", cfg
        )
        worker.host_key.connect(
            lambda host, key, w=worker: w.answer_key(
                QMessageBox.question(
                    self,
                    "首次连接 Nano",
                    f"主机：{host}\n密钥指纹：{key}\n请核对这是你的设备。是否信任并保存此密钥？",
                )
                == QMessageBox.StandardButton.Yes
            )
        )
        worker.inspected.connect(self.nano_inspected)
        self.attach_worker("nano", worker)

    def attach_worker(self, key, worker):
        """@brief 持有线程、连接数据与结束信号，然后启动。
        @param key 数据源键，如 fc 或 nano。
        @param worker 尚未启动的 Worker 实例。
        """
        self.workers[key] = worker
        worker.record.connect(self.receive)
        worker.message.connect(lambda text, k=key: self.log(text, k))
        worker.failure.connect(lambda text, k=key: self.error(text, k))
        # 闭包固定这次的 key 和 worker，结束时能确认删除的仍是同一个实例。
        worker.finished.connect(lambda: self.worker_finished(key, worker))
        worker.start()

    def worker_finished(self, key, worker):
        """@brief 仅移除仍对应此实例的数据源，再延迟销毁 Qt 对象。
        @note 实例比较避免旧线程的结束回调误删后来创建的同名线程。
        """
        if self.workers.get(key) is worker:
            self.workers.pop(key, None)
        self.log(f"{key} 操作已结束", key)
        worker.deleteLater()

    def stop_worker(self, key):
        """@brief 请求指定数据源停止，保留引用等待 finished 清理。
        """
        if key in self.workers:
            self.workers[key].stop()
            self.log(f"正在停止 {key}…", key)

    def stop_sources(self):
        """@brief 停止飞控接收、演示或回放，并结束录制。
        """
        self.mode = "idle"
        self.replay_playing = False
        self.stop_worker("fc")
        self.stop_record()
        self.mode_label.setText("已停止 · 面板保留最后数据")
        self._sync_mode_dot()

    def receive(self, item):
        """@brief 实时、演示与回放共用的记录入口。
        @param item schema=1 数据字典。
        @note 先校验并按需录制，再按类型分发；空闲状态忽略已排队到达的记录。录制失败会停止该次数据更新。
        """
        if self.mode == "idle":
            return
        try:
            validate_record(item)
            if self.recorder:
                self.recorder.write(item)
        except (ValueError, OSError) as exc:
            self.stop_record()
            self.log(f"数据/录制错误：{exc}")
            return
        if item["type"] == "attitude":
            for key, tile in self.angle_tiles.items():
                tile.set_value(f"{item[f'{key}_deg']:.1f}")
            self.attitude.angles = [
                item[k] for k in ("roll_deg", "pitch_deg", "yaw_deg")
            ]
            self.attitude.update()
            self.attitude_time = time.monotonic()
            self.attitude_status.setText(f"来源：{item.get('source', '未知')}")
            # 过期提示由 tick 改成琥珀色，收到新帧必须清掉，否则一次短暂断流会让状态永久留黄。
            self.attitude_status.setProperty("tone", "")
            self.attitude_status.style().unpolish(self.attitude_status)
            self.attitude_status.style().polish(self.attitude_status)
        else:
            armed = bool(item.get("armed"))
            self.heartbeat.set_value(
                f"系统 {item.get('system_id', '?')} · {'已解锁' if armed else '未解锁'}",
                tone="ok" if armed else "",
            )

    def toggle_record(self):
        """@brief 仅在实时或演示模式创建新日志；再次点击则关闭录制。
        """
        if self.recorder:
            self.stop_record()
            return
        if self.mode not in ("live", "demo"):
            self.error("请先开始演示或实测采集。回放数据不重复录制。")
            return
        prefix = "DEMO" if self.mode == "demo" else "LIVE"
        path = ROOT / "logs" / f"{prefix}_{datetime.now():%Y%m%d_%H%M%S_%f}.jsonl"
        try:
            self.recorder = Recorder(path)
        except OSError as exc:
            self.error(str(exc))
            return
        self.record_button.setText("■ 停止录制")
        self.record_button.setProperty("variant", "danger")
        self.record_button.style().unpolish(self.record_button)
        self.record_button.style().polish(self.record_button)
        self._sync_mode_dot()
        self.log(f"正在录制：{path.name}")

    def stop_record(self):
        """@brief 先解除窗口的录制引用再关闭文件，后续记录不再写入。
        """
        if self.recorder:
            recorder = self.recorder
            self.recorder = None
            recorder.close()
            self.log(f"日志已保存：{recorder.path.name}（{recorder.count} 条）")
        self.record_button.setText("● 开始录制")
        self.record_button.setProperty("variant", "")
        self.record_button.style().unpolish(self.record_button)
        self.record_button.style().polish(self.record_button)
        self._sync_mode_dot()

    def choose_replay(self):
        """@brief 从文件对话框取得 JSONL 路径并交给 open_replay。
        """
        path, _ = QFileDialog.getOpenFileName(
            self, "选择日志", str(ROOT / "logs"), "JSONL (*.jsonl)"
        )
        if path:
            self.open_replay(path)

    def open_replay(self, path):
        """@brief 完整校验日志后切换为回放，加载失败保留原状态。
        @param path JSONL 日志路径。
        @note 回放保留文件顺序，以电脑录制时间确定间隔；不直接对齐不同设备的启动时钟。
        """
        if "fc" in self.workers:
            self.error("请先断开飞控串口，再打开回放。")
            return
        try:
            records = load_recording(path)
        except (OSError, ValueError) as exc:
            self.error(str(exc))
            return
        self.stop_record()
        self.mode = "replay"
        self.replay = records
        self.replay_index = 0
        self.replay_time = 0
        self.replay_playing = False
        self.reset_views()
        self.mode_label.setText("日志回放 · 历史记录")
        self._sync_mode_dot()
        sources = sorted({r.get("source", "未知") for _, r in records})
        duration = records[-1][0]
        self.replay_tiles["records"].set_value(f"{len(records):,}")
        self.replay_tiles["duration"].set_value(f"{duration:.2f}")
        self.replay_tiles["sources"].set_value("、".join(map(str, sources)))
        self.replay_info.setPlainText(
            f"文件：{path}\n记录：{len(records)}\n时长：{duration:.2f} 秒\n来源：{'、'.join(map(str, sources))}"
        )
        self.replay_label.setText(f"{Path(path).name} · 0.00 / {duration:.2f} 秒")
        if hasattr(self, "onboard_panel") and self.onboard_panel is not None:
            self.onboard_panel.show_replay_bar(True)
            self.onboard_panel.select_left_view(1)
            self.tabs.setCurrentWidget(self.onboard_panel)
        self.log("日志已加载，点击播放。")

    def play_pause(self):
        """@brief 切换回放播放状态；到末尾后再次播放会从头重置。
        """
        if not self.replay or self.mode != "replay":
            return
        if self.replay_index >= len(self.replay):
            self.replay_index = 0
            self.replay_time = 0
            self.reset_views()
        self.replay_playing = not self.replay_playing
        self._sync_mode_dot()

    def seek(self):
        """@brief 将 0–1000 进度映射到日志秒数，并恢复目标时刻之前各类型的最新帧。
        """
        if not self.replay or self.mode != "replay":
            return
        target = self.slider.value() / 1000 * self.replay[-1][0]
        self.replay_time = target
        self.replay_index = 0
        latest = {}
        self.reset_views()
        # 1. 从头扫描到目标秒数，留下每种记录的最新一条。
        while (
            self.replay_index < len(self.replay)
            and self.replay[self.replay_index][0] <= target
        ):
            item = self.replay[self.replay_index][1]
            latest[item["type"]] = item
            self.replay_index += 1
        # 2. 通过统一入口恢复画面；索引已指向目标后的首条，继续播放不重复分发。
        for item in latest.values():
            self.receive(item)

    def tick(self):
        """@brief 推进演示或回放，并检查实时数据是否过期。
        @note 使用实际单调时钟间隔乘播放倍率；一次补发所有到期记录，避免界面调度延迟造成漏帧。
        """
        now = time.monotonic()
        dt = now - self.previous_tick
        self.previous_tick = now
        if self.mode == "demo":
            for item in demonstration(now - self.demo_start, self.demo_sequence):
                self.receive(item)
            self.demo_sequence += 1
        elif self.mode == "replay" and self.replay_playing:
            # 1. Qt 定时器会受界面忙碌影响，所以用两次回调的实际秒差推进时间。
            self.replay_time += dt * self.speed.value()
            # 2. 用 while 补齐本次时间窗中的所有帧，倍率加快也不会只显示一条。
            while (
                self.replay_index < len(self.replay)
                and self.replay[self.replay_index][0] <= self.replay_time
            ):
                self.receive(self.replay[self.replay_index][1])
                self.replay_index += 1
            # 3. 显示进度限制在末尾；全部帧发完后暂停，保留最后画面。
            end = self.replay[-1][0]
            self.slider.setValue(
                int(min(1, self.replay_time / end) * 1000) if end else 1000
            )
            self.replay_label.setText(
                f"{min(self.replay_time, end):.2f} / {end:.2f} 秒"
            )
            if self.replay_index >= len(self.replay):
                self.replay_playing = False
                self._sync_mode_dot()
        if self.mode != "replay" and self.attitude_time and now - self.attitude_time > 2:
            self.attitude_status.setText("姿态数据已过期")
            self.attitude_status.setProperty("tone", "warn")
            self.attitude_status.style().unpolish(self.attitude_status)
            self.attitude_status.style().polish(self.attitude_status)

    def save_settings(self, checked=False, silent=False):
        """@brief 将 SSH 连接、无人机编号和外观设置保存为 config/local.json。
        @param checked 接收按钮 clicked 的布尔参数，本方法不使用。
        @param silent 为真时省略成功日志。
        """
        value = {
            "ssh": self.settings(),
            "vehicle": self.nano_vehicle.value(),
            "dark": self.dark,
        }
        try:
            (ROOT / "config" / "local.json").write_text(
                json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        except OSError as exc:
            self.error(str(exc))
            return
        if not silent:
            self.log("配置已保存（不含密码）", "nano")

    def load_settings(self):
        """@brief 从本地配置恢复表单和外观；缺失或解析失败时保留控件当前值。
        """
        path = ROOT / "config" / "local.json"
        if not path.exists():
            return
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
            ssh = value.get("ssh", {})
            self.nano_host.setText(ssh.get("host", ""))
            self.nano_user.setText(ssh.get("user", "root"))
            self.nano_port.setValue(int(ssh.get("port", 22)))
            self.nano_vehicle.setValue(int(value.get("vehicle", 0)))
            if isinstance(value.get("dark"), bool):
                self.dark = value["dark"]
        except (ValueError, TypeError, OSError):
            pass

    def open_path(self, path):
        """@brief 检查路径存在后交给系统关联程序打开。
        """
        if not Path(path).exists():
            self.error(f"文件不存在：{path}")
            return
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(path)))

    def launch_qgc(self):
        """@brief 打开项目附带的 QGroundControl。
        """
        self.open_path(ROOT / "tools" / "QGroundControl" / "bin" / "QGroundControl.exe")

    def launch_moba(self):
        """@brief 查找并打开项目工具目录中的 MobaXterm。
        """
        paths = list((ROOT / "tools" / "MobaXterm").glob("MobaXterm*.exe"))
        if paths:
            self.open_path(paths[0])
        else:
            self.error("MobaXterm 可执行文件缺失")

    def launch_rufus(self):
        """@brief 经界面确认后打开写卡工具，后续磁盘选择由该工具处理。
        """
        answer = QMessageBox.information(
            self,
            "写卡工具",
            "将打开 Rufus。写镜像会清空你在 Rufus 中选中的磁盘，请只选择用于 Nano 的 TF 卡。此按钮不会自动写入。",
            QMessageBox.StandardButton.Ok | QMessageBox.StandardButton.Cancel,
        )
        if answer == QMessageBox.StandardButton.Ok:
            self.open_path(ROOT / "tools" / "rufus-4.15p.exe")

    def launch_code(self):
        """@brief 使用本机 VS Code 打开项目；程序缺失时打开项目目录。
        """
        exe = (
            Path(os.environ["LOCALAPPDATA"])
            / "Programs"
            / "Microsoft VS Code"
            / "Code.exe"
        )
        if exe.exists():
            subprocess.Popen([str(exe), str(ROOT)])
        else:
            self.open_path(ROOT)

    def build_nano(self):
        """@brief 通过 QProcess 异步编译 Nano 发现信标。
        @note process 引用同时作为并发编译门控；结束或启动错误回调释放该引用。
        """
        if self.build_process is not None:
            return
        self.build_process = QProcess(self)
        self.build_process.setWorkingDirectory(str(ROOT))
        self.build_process.setProcessChannelMode(
            QProcess.ProcessChannelMode.MergedChannels
        )
        self.build_process.readyReadStandardOutput.connect(
            lambda: self.tool_log.appendPlainText(
                bytes(self.build_process.readAllStandardOutput()).decode(
                    "utf-8", "replace"
                )
            )
        )

        def done(code, status):
            """@brief 编译进程退出后显示退出码，解除并发编译门控。
            @param code 子进程退出码。
            @param status Qt 退出状态，由信号提供，此处不使用。
            """
            self.tool_log.appendPlainText(f"编译结束，退出码 {code}")
            self.build_process.deleteLater()
            self.build_process = None

        def failed(error):
            """@brief 接收 QProcess 错误并释放编译进程引用。
            @param error Qt 进程错误枚举。
            """
            self.tool_log.appendPlainText(f"无法启动编译：{error}")
            self.build_process.deleteLater()
            self.build_process = None

        self.build_process.finished.connect(done)
        self.build_process.errorOccurred.connect(failed)
        self.build_process.start(
            str(ROOT / ".venv" / "Scripts" / "python.exe"),
            [str(ROOT / "scripts" / "build_nano.py")],
        )

    def closeEvent(self, event):
        """@brief 在后台任务结束后关闭窗口、日志和飞行曲线对话框。
        @param event Qt 关闭事件；仍有连接或编译时忽略本次关闭。
        """
        if self.build_process is not None:
            self.error("编译仍在运行，请等待结束后关闭。")
            event.ignore()
            return
        if not self._close_pending:
            self._close_pending = True
            self.tabs.setEnabled(False)
            self.stop_sources()
            self.timer.stop()
            self.attitude.stop()
            if hasattr(self, "tab_bar"):
                self.tab_bar.stop()
            for item in (
                getattr(self, "mode_dot", None),
                getattr(self, "pair_dot", None),
                getattr(self, "events_drawer", None),
                getattr(self, "replay_details_drawer", None),
            ):
                if item is not None:
                    item.stop()
        # 关闭请求保持 Qt 事件循环运转；完成回调仍可安全访问主窗口及子控件。
        ready = self.gazebo_panel.shutdown() and self.onboard_panel.shutdown()
        if self.workers or not ready:
            self.statusBar().showMessage("正在关闭连接与日志读取…")
            self._close_timer.start(100)
            event.ignore()
            return
        self._close_timer.stop()
        self.stop_record()
        self.save_settings(silent=True)
        event.accept()


def main():
    """@brief 创建 QApplication、配置外观并进入 Qt 事件循环。
    @note --gazebo 仅选择启动时显示的页签；--dark 与 --light 覆盖本地保存的外观偏好。
    """
    app = QApplication(sys.argv)
    dark = None
    if "--dark" in sys.argv:
        dark = True
    elif "--light" in sys.argv:
        dark = False
    theme.apply_theme(app, bool(dark) if dark is not None else LabWindow._system_dark())
    window = LabWindow()
    if dark is not None:
        window.apply_theme(dark)
    if "--gazebo" in sys.argv:
        window.tabs.setCurrentWidget(window.gazebo_panel)
    elif "--onboard" in sys.argv:
        window.tabs.setCurrentWidget(window.onboard_panel)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
