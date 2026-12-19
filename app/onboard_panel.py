"""@file onboard_panel.py
@brief 真机机载主控（drone-onboard）实时定位雷达图、ToF 墙面投影与 NPU 视觉四角点可视化调试面板。
@note 支持有线 USB 虚拟网卡（自动识别 10.x.y.1）与局域网/热点 Wi-Fi 无线 SSH 连接；
      纯遥测模式通过 JSONL 绘制地图轨迹、ToF 落点与视觉观测；按需连接 JPEG 预览或抓拍单帧。
"""

from collections import deque
from datetime import datetime
import errno
import hashlib
import json
import math
import queue
import select
import shlex
import socket
import struct
import threading
import time
from pathlib import Path

import paramiko
from PySide6.QtCore import QPointF, QRectF, QSignalBlocker, Qt, Signal
from PySide6.QtGui import (
    QColor,
    QFont,
    QImage,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QPolygonF,
    QRadialGradient,
)
from PySide6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QSplitter,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from . import theme
from .nano_auth import connect_nano_ssh, find_paired_board, load_paired_boards
from .nano_discovery import format_discovered_board_label
from .ui_motion import PulseDot, SmoothDrawer, apply_pointing_cursors, fade_in_widget
from .widgets import StatTile
from .workers import InteractiveHostKey, NanoDiscoveryWorker, Worker
from scripts.nano_cli import (
    BOARD_MMF_LD_PATH,
    CAMERA_BINARY_PATH,
    ONBOARD_BINARY_PATH,
    REMOTE_CAMERA_BINARY,
    REMOTE_ONBOARD_BINARY,
    deploy_binary,
    deploy_onboard_config,
)

ARMOR_CLASS_NAMES = (
    "哨兵(G)",
    "1号英雄",
    "2号工程",
    "3号步兵",
    "4号步兵",
    "5号步兵",
    "前哨站",
    "基地",
    "基地大装甲",
)

ARMOR_COLOR_NAMES = {
    0: ("蓝方", "#3b82f6"),
    1: ("红方", "#ef4444"),
    2: ("白色", "#cbd5e1"),
}

BOARD_LD_PATH = "/usr/bin/lib:/usr/bin/dl_lib:/mnt/system/lib:/mnt/system/usr/lib:/usr/lib"
DEFAULT_CAMERA_SHM_NAME = "/drone_camera_ring"
DEFAULT_CAMERA_SHM_URI = "shm:///drone_camera_ring"
DEFAULT_PREVIEW_PORT = 5600

PREVIEW_PROFILES = {
    "off": {
        "label": "关闭（纯遥测 0 开销）",
        "enabled": False,
        "width": 320,
        "height": 240,
        "fps": 10,
        "quality": 50,
    },
    "eco": {
        "label": "省资源 320×240 @ 10 FPS",
        "enabled": True,
        "width": 320,
        "height": 240,
        "fps": 10,
        "quality": 50,
    },
    "balanced": {
        "label": "均衡 480×360 @ 15 FPS",
        "enabled": True,
        "width": 480,
        "height": 360,
        "fps": 15,
        "quality": 58,
    },
    "hd": {
        "label": "高清 640×480 @ 25 FPS",
        "enabled": True,
        "width": 640,
        "height": 480,
        "fps": 25,
        "quality": 68,
    },
}

_DJPG_HEADER = struct.Struct("<4sIQI")
_PREVIEW_TELEMETRY_STATUS = "纯遥测 · 画面预览关闭"

APRILTAG_MODE_LABELS = {
    "pre_takeoff_init": "起飞前对齐",
    "pre_takeoff_collecting": "圆均值采样中",
    "in_flight_fuse": "飞行EKF纠偏",
    "bench_observe": "观瞄测距",
    "rejected": "防翻折/误差剔除",
    "none": "未命中",
}

VISION_PRESET_SPECS = {
    "armor_only": {
        "label": "纯装甲板",
        "armor_share_pct": 100.0,
        "armor_enabled": True,
        "armor_max_hz": 0.0,
        "armor_nice": 0,
        "apriltag_enabled": False,
        "apriltag_max_hz": 0.0,
        "apriltag_nice": 15,
    },
    "armor_priority": {
        "label": "装甲板优先",
        "armor_share_pct": 80.0,
        "armor_enabled": True,
        "armor_max_hz": 0.0,
        "armor_nice": 0,
        "apriltag_enabled": True,
        "apriltag_max_hz": 2.0,
        "apriltag_nice": 10,
    },
    "balanced": {
        "label": "均衡双开",
        "armor_share_pct": 50.0,
        "armor_enabled": True,
        "armor_max_hz": 10.0,
        "armor_nice": 2,
        "apriltag_enabled": True,
        "apriltag_max_hz": 6.0,
        "apriltag_nice": 2,
    },
    "apriltag_priority": {
        "label": "AprilTag优先",
        "armor_share_pct": 20.0,
        "armor_enabled": True,
        "armor_max_hz": 4.0,
        "armor_nice": 10,
        "apriltag_enabled": True,
        "apriltag_max_hz": 12.0,
        "apriltag_nice": 0,
    },
    "apriltag_only": {
        "label": "纯AprilTag",
        "armor_share_pct": 0.0,
        "armor_enabled": False,
        "armor_max_hz": 0.0,
        "armor_nice": 15,
        "apriltag_enabled": True,
        "apriltag_max_hz": 0.0,
        "apriltag_nice": 0,
    },
    "custom": {
        "label": "自定义",
    },
}


def map_inference_point_to_viewport(px, py, infer_width, infer_height, vx, vy, vw, vh):
    """将推理分辨率下的像素坐标映射到预览视窗。"""
    infer_w = float(infer_width) if infer_width > 0 else 640.0
    infer_h = float(infer_height) if infer_height > 0 else 480.0
    return QPointF(vx + (float(px) / infer_w) * vw, vy + (float(py) / infer_h) * vh)


def extract_djpg_frames(buf: bytearray):
    """从缓冲区原地弹出完整 DJPG 帧，返回 (JPEG 字节、序号、采集 FPS) 列表。"""
    frames = []
    offset = 0
    while offset < len(buf):
        start = buf.find(b"DJPG", offset)
        if start < 0:
            tail_start = offset
            offset = len(buf)
            for prefix_len in (3, 2, 1):
                if offset - prefix_len >= tail_start and buf.endswith(b"DJPG"[:prefix_len]):
                    offset -= prefix_len
                    break
            break
        offset = start
        if len(buf) - start < _DJPG_HEADER.size:
            break
        _, jpeg_len, seq, fps10 = _DJPG_HEADER.unpack_from(buf, start)
        if not 1 <= jpeg_len <= 1_500_000:
            offset += 1
            continue
        payload_start = start + _DJPG_HEADER.size
        end = payload_start + jpeg_len
        if len(buf) < end:
            break
        frames.append((bytes(buf[payload_start:end]), seq, fps10 / 10.0))
        offset = end
    del buf[:offset]
    return frames


def build_vision_resource_command(
    *,
    preset=None,
    armor_share_pct=None,
    armor_enabled=None,
    armor_max_hz=None,
    armor_nice=None,
    apriltag_enabled=None,
    apriltag_max_hz=None,
    apriltag_nice=None,
    auto_flight_policy=False,
    source="host_gui",
):
    """构造发往板端 drone-onboard 的单行视觉资源动态调配 JSON 指令字典。"""
    payload = {
        "cmd": "set_vision_resource",
        "auto_flight_policy": bool(auto_flight_policy),
        "source": str(source or "host_gui"),
    }
    if preset is not None:
        if preset not in VISION_PRESET_SPECS:
            raise ValueError(f"未知算力预设档位：{preset}")
        payload["preset"] = preset
    if armor_share_pct is not None:
        payload["armor_share_pct"] = max(0.0, min(100.0, float(armor_share_pct)))
    if armor_enabled is not None:
        payload["armor_enabled"] = bool(armor_enabled)
    if armor_max_hz is not None:
        payload["armor_max_hz"] = max(0.0, min(120.0, float(armor_max_hz)))
    if armor_nice is not None:
        payload["armor_nice"] = max(-20, min(19, int(armor_nice)))
    if apriltag_enabled is not None:
        payload["apriltag_enabled"] = bool(apriltag_enabled)
    if apriltag_max_hz is not None:
        payload["apriltag_max_hz"] = max(0.0, min(60.0, float(apriltag_max_hz)))
    if apriltag_nice is not None:
        payload["apriltag_nice"] = max(-20, min(19, int(apriltag_nice)))
    return payload


def load_arena_geometry(config_path):
    """从机载配置 JSON 解析场地墙段、初始位姿与各颗 ToF 安装外参。"""
    cfg_file = Path(config_path).resolve()
    raw = json.loads(cfg_file.read_text(encoding="utf-8"))
    map_ref = raw.get("map", "")
    geo_file = (cfg_file.parent / map_ref).resolve() if map_ref else cfg_file
    geo = json.loads(geo_file.read_text(encoding="utf-8")) if map_ref else raw

    walls = []
    for item in geo.get("walls", []):
        try:
            walls.append(
                (
                    float(item["x1"]),
                    float(item["y1"]),
                    float(item["x2"]),
                    float(item["y2"]),
                )
            )
        except (KeyError, TypeError, ValueError):
            continue

    init_pos = raw.get("initial_position_m", [0.0, 0.0, 0.0])
    init_yaw = float(raw.get("initial_yaw_rad", 0.0))
    mounts = []
    for sensor in raw.get("sensors", []):
        m = sensor.get("mount", {})
        trans = m.get("translation_m", [0.0, 0.0, 0.0])
        mounts.append(
            {
                "translation_m": [float(trans[0]), float(trans[1]), float(trans[2])],
                "roll_rad": float(m.get("roll_rad", 0.0)),
                "pitch_down_rad": float(m.get("pitch_down_rad", 0.0)),
                "yaw_rad": float(m.get("yaw_rad", 0.0)),
                "hfov_rad": float(m.get("horizontal_fov_rad", 0.7854)),
                "vfov_rad": float(m.get("vertical_fov_rad", 0.7854)),
                "min_range_m": float(m.get("min_range_m", 0.05)),
                "max_range_m": float(m.get("max_range_m", 4.0)),
            }
        )
    apriltags = []
    atag_block = raw.get("apriltag") or {}
    tag_items = atag_block.get("tags") if isinstance(atag_block.get("tags"), list) else atag_block.get("landmarks", [])
    for item in tag_items or []:
        try:
            pos = item.get("position_m", [0.0, 0.0, 0.0])
            rpy = item.get("rpy_rad", [0.0, 0.0, 0.0])
            apriltags.append(
                {
                    "id": int(item["id"]),
                    "size_m": float(item.get("size_m", 0.16)),
                    "position_m": [float(pos[0]), float(pos[1]), float(pos[2])],
                    "rpy_rad": [float(rpy[0]), float(rpy[1]), float(rpy[2])],
                }
            )
        except (KeyError, TypeError, ValueError, IndexError):
            continue

    return {
        "walls": walls,
        "initial_position_m": [float(init_pos[0]), float(init_pos[1]), float(init_pos[2])],
        "initial_yaw_rad": init_yaw,
        "mounts": mounts,
        "apriltags": apriltags,
        "raw_config": raw,
    }


def project_tof_points_enu(position_m, yaw_rad, mount, distance_mm, valid_mask):
    """将单颗 ToF 方阵的有效测距点从传感器视锥投射到世界 ENU 平面。"""
    side = math.isqrt(len(distance_mm))
    if side == 0 or not side * side == len(distance_mm) == len(valid_mask):
        return []
    tx, ty, _tz = mount["translation_m"]
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    ox = position_m[0] + cy * tx - sy * ty
    oy = position_m[1] + sy * tx + cy * ty

    s_yaw = yaw_rad + mount["yaw_rad"]
    pitch_down = mount["pitch_down_rad"]
    cp = math.cos(pitch_down)
    hfov = mount["hfov_rad"]
    vfov = mount["vfov_rad"]
    d_min = mount["min_range_m"]
    d_max = mount["max_range_m"]

    tan_h = math.tan(hfov * 0.5)
    tan_v = math.tan(vfov * 0.5)
    half_side = side / 2
    center = (side - 1) / 2
    hits = []
    for idx, (distance, valid) in enumerate(zip(distance_mm, valid_mask)):
        if not valid:
            continue
        depth_m = distance * 0.001
        if not (d_min <= depth_m <= d_max):
            continue
        row, col = divmod(idx, side)
        u = ((center - col) / half_side) * tan_h
        v = ((center - row) / half_side) * tan_v
        # 轴向深度 depth_m 沿传感器前轴，水平投影需扣除下俯角 pitch_down
        fwd_horiz = depth_m * cp - depth_m * v * math.sin(pitch_down)
        left_horiz = depth_m * u
        cs, ss = math.cos(s_yaw), math.sin(s_yaw)
        wx = ox + cs * fwd_horiz - ss * left_horiz
        wy = oy + ss * fwd_horiz + cs * left_horiz
        hits.append((wx, wy))
    return (ox, oy), hits


class RealArenaMap(QWidget):
    """@brief 真机 2D 场地墙面地图：绘制先验墙段、起点、估计轨迹、航向/速度矢量与 ToF 落点。"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(380, 330)
        self.setMouseTracking(True)
        self.dark = False
        self.walls = []
        self.initial_pos = [0.0, 0.0, 0.0]
        self.initial_yaw = 0.0
        self.mounts = []
        self.apriltags = []
        self.trail = deque(maxlen=600)
        self.latest_loc = None
        self.tof_frames = {}
        self.show_rays = True
        self._hover_world = None

    def set_theme(self, dark):
        self.dark = bool(dark)
        self.update()

    def set_arena(self, geometry):
        self.walls = list(geometry.get("walls", []))
        self.initial_pos = list(geometry.get("initial_position_m", [0.0, 0.0, 0.0]))
        self.initial_yaw = float(geometry.get("initial_yaw_rad", 0.0))
        self.mounts = list(geometry.get("mounts", []))
        self.apriltags = list(geometry.get("apriltags", []))
        self.update()

    def reset_state(self):
        self.trail.clear()
        self.latest_loc = None
        self.tof_frames.clear()
        self.update()

    def update_localization(self, record):
        pos = record.get("position_m")
        if isinstance(pos, list) and len(pos) == 3:
            self.latest_loc = record
            self.trail.append((float(pos[0]), float(pos[1])))
            self.update()

    def update_tof(self, record):
        sidx = record.get("sensor")
        if isinstance(sidx, int) and sidx >= 0:
            self.tof_frames[sidx] = record
            self.update()

    def _bounds(self):
        xs = [self.initial_pos[0]]
        ys = [self.initial_pos[1]]
        for x1, y1, x2, y2 in self.walls:
            xs.extend((x1, x2))
            ys.extend((y1, y2))
        for tag in self.apriltags:
            xs.append(tag['position_m'][0])
            ys.append(tag['position_m'][1])
        for px, py in self.trail:
            xs.append(px)
            ys.append(py)
        xmin, xmax = min(xs) - 0.6, max(xs) + 0.6
        ymin, ymax = min(ys) - 0.6, max(ys) + 0.6
        if xmax - xmin < 2.0:
            mid = 0.5 * (xmin + xmax)
            xmin, xmax = mid - 1.5, mid + 1.5
        if ymax - ymin < 2.0:
            mid = 0.5 * (ymin + ymax)
            ymin, ymax = mid - 1.5, mid + 1.5
        return xmin, xmax, ymin, ymax

    def _frame_geometry(self):
        x0, x1, y0, y1 = self._bounds()
        pad = 38
        scale = min(
            max(1.0, self.width() - 2 * pad) / (x1 - x0),
            max(1.0, self.height() - 2 * pad) / (y1 - y0),
        )
        left = (self.width() - (x1 - x0) * scale) * 0.5
        top = (self.height() - (y1 - y0) * scale) * 0.5
        frame = QRectF(left, top, (x1 - x0) * scale, (y1 - y0) * scale)
        return x0, x1, y0, y1, scale, left, top, frame

    def mouseMoveEvent(self, event):
        x0, _x1, _y0, y1, scale, left, top, frame = self._frame_geometry()
        pos = event.position()
        if frame.contains(pos) and scale > 0:
            wx = x0 + (pos.x() - left) / scale
            wy = y1 - (pos.y() - top) / scale
            self._hover_world = (wx, wy)
            self.update()
        elif self._hover_world is not None:
            self._hover_world = None
            self.update()
        super().mouseMoveEvent(event)

    def leaveEvent(self, event):
        if self._hover_world is not None:
            self._hover_world = None
            self.update()
        super().leaveEvent(event)

    def paintEvent(self, _event):
        t = theme.tokens(self.dark)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor(t["surface"]))

        x0, x1, y0, y1, scale, left, top, frame = self._frame_geometry()

        def xy(pt):
            return QPointF(left + (pt[0] - x0) * scale, top + (y1 - pt[1]) * scale)

        # 1. 米制背景网格与坐标刻度
        raw_step = max(x1 - x0, y1 - y0) / 6.0
        step = next((s for s in (0.2, 0.5, 1.0, 2.0, 5.0, 10.0) if raw_step <= s), 10.0)
        p.setFont(QFont("Microsoft YaHei UI", 8))
        p.setClipRect(frame)
        p.setPen(QPen(QColor(t["grid"]), 1))
        gx = math.ceil(x0 / step) * step
        while gx <= x1:
            pt = xy((gx, y0))
            p.drawLine(QPointF(pt.x(), frame.top()), QPointF(pt.x(), frame.bottom()))
            gx = round(gx + step, 6)
        gy = math.ceil(y0 / step) * step
        while gy <= y1:
            pt = xy((x0, gy))
            p.drawLine(QPointF(frame.left(), pt.y()), QPointF(frame.right(), pt.y()))
            gy = round(gy + step, 6)

        # 2. 先验地图墙段
        p.setPen(QPen(QColor(t["ink_soft"]), 2.6))
        for wx1, wy1, wx2, wy2 in self.walls:
            p.drawLine(xy((wx1, wy1)), xy((wx2, wy2)))

        # 3. 初始起点标记 H
        hp = xy(self.initial_pos[:2])
        p.setPen(QPen(QColor(t["danger"]), 1.5))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawRect(QRectF(hp.x() - 7, hp.y() - 7, 14, 14))
        p.drawText(QPointF(hp.x() + 10, hp.y() + 4), "H")

        # 3b. 已知世界坐标 AprilTag 基准地标
        for tag in self.apriltags:
            tp = xy(tag["position_m"][:2])
            p.setPen(QPen(QColor("#06b6d4"), 1.8))
            p.setBrush(QColor(6, 182, 212, 45))
            p.drawRect(QRectF(tp.x() - 6, tp.y() - 6, 12, 12))
            p.setPen(QColor("#06b6d4"))
            p.drawText(QPointF(tp.x() + 9, tp.y() - 4), f"T#{tag['id']}")

        # 4. 实时 ToF 落点投影
        pose_pos = self.latest_loc["position_m"] if self.latest_loc else self.initial_pos
        pose_yaw = float(self.latest_loc.get("yaw_rad", self.initial_yaw)) if self.latest_loc else self.initial_yaw
        if self.show_rays and self.tof_frames and self.mounts:
            for sidx, rec in sorted(self.tof_frames.items()):
                if sidx >= len(self.mounts):
                    continue
                proj = project_tof_points_enu(
                    pose_pos,
                    pose_yaw,
                    self.mounts[sidx],
                    rec.get("distance_mm", []),
                    rec.get("valid", []),
                )
                if not proj:
                    continue
                origin_xy, hits = proj
                scolor = QColor(theme.sensor_color(sidx, self.dark))
                origin_pt = xy(origin_xy)
                ray_pen = QPen(QColor(scolor.red(), scolor.green(), scolor.blue(), 42), 1.0)
                p.setPen(ray_pen)
                for hx, hy in hits[::2]:
                    p.drawLine(origin_pt, xy((hx, hy)))
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(scolor)
                for hx, hy in hits:
                    hpt = xy((hx, hy))
                    p.drawEllipse(hpt, 2.6, 2.6)

        # 5. 估计运动轨迹与当前位姿箭头
        if len(self.trail) >= 2:
            pts = [xy(item) for item in self.trail]
            accent_col = QColor(t["accent"])
            chunks = min(6, len(pts) - 1)
            step_n = max(1, (len(pts) - 1) // chunks)
            for start in range(0, len(pts) - 1, step_n):
                end = min(len(pts) - 1, start + step_n)
                ratio = (end / max(1, len(pts) - 1))
                seg_col = QColor(accent_col)
                seg_col.setAlpha(int(65 + 190 * ratio))
                path = QPainterPath(pts[start])
                for pt in pts[start + 1 : end + 1]:
                    path.lineTo(pt)
                pen = QPen(seg_col, 1.5 + 1.0 * ratio)
                pen.setCapStyle(Qt.PenCapStyle.RoundCap)
                p.setPen(pen)
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawPath(path)

        if self.latest_loc is not None:
            cur_pt = xy(pose_pos[:2])
            unc = float(self.latest_loc.get("xy_uncertainty_m", 0.0) or 0.0)
            if self.latest_loc.get("xy_valid") and unc > 0.005:
                rad_px = min(80.0, unc * scale)
                p.setPen(QPen(QColor(t["accent"]), 1.0, Qt.PenStyle.DashLine))
                p.setBrush(QColor(t["accent_soft"]))
                p.drawEllipse(cur_pt, rad_px, rad_px)
            halo = QRadialGradient(cur_pt, 14.0)
            h_col = QColor(t["ok"] if self.latest_loc.get("xy_valid") else t["warn"])
            h_col.setAlpha(95)
            halo.setColorAt(0.0, h_col)
            halo.setColorAt(1.0, QColor(h_col.red(), h_col.green(), h_col.blue(), 0))
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(halo)
            p.drawEllipse(cur_pt, 14.0, 14.0)
            nose = xy((pose_pos[0] + math.cos(pose_yaw) * 0.30, pose_pos[1] + math.sin(pose_yaw) * 0.30))
            p.setPen(QPen(QColor(t["ok"] if self.latest_loc.get("xy_valid") else t["warn"]), 2.6))
            p.drawLine(cur_pt, nose)
            p.setBrush(QColor(t["accent"]))
            p.drawEllipse(cur_pt, 5.0, 5.0)
        else:
            p.setPen(QColor(t["ink_muted"]))
            p.setFont(QFont("Microsoft YaHei UI", 11))
            p.drawText(frame, Qt.AlignmentFlag.AlignCenter, "等待真机定位或回放数据…")

        if self._hover_world is not None:
            hpt = xy(self._hover_world)
            cross_col = QColor(t["accent"])
            cross_col.setAlpha(110)
            p.setPen(QPen(cross_col, 1.0, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(hpt.x(), frame.top()), QPointF(hpt.x(), frame.bottom()))
            p.drawLine(QPointF(frame.left(), hpt.y()), QPointF(frame.right(), hpt.y()))
            coord_txt = f"X {self._hover_world[0]:+.2f} m · Y {self._hover_world[1]:+.2f} m"
            p.setFont(QFont("Consolas", 8))
            fm = p.fontMetrics()
            bw = fm.horizontalAdvance(coord_txt) + 14
            bh = 20
            pill = QRectF(frame.right() - bw - 8, frame.bottom() - bh - 8, bw, bh)
            p.setPen(QPen(QColor(t["accent_border"]), 1.0))
            pill_bg = QColor(t["surface"])
            pill_bg.setAlpha(230)
            p.setBrush(pill_bg)
            p.drawRoundedRect(pill, 6, 6)
            p.setPen(QColor(t["ink"]))
            p.drawText(pill, Qt.AlignmentFlag.AlignCenter, coord_txt)

        p.setClipping(False)
        p.setPen(QColor(t["ink_muted"]))
        p.setFont(QFont("Microsoft YaHei UI", 8))
        gx = math.ceil(x0 / step) * step
        while gx <= x1:
            pt = xy((gx, y0))
            p.drawText(QRectF(pt.x() - 24, frame.bottom() + 4, 48, 14), Qt.AlignmentFlag.AlignCenter, f"{gx:g}")
            gx = round(gx + step, 6)
        gy = math.ceil(y0 / step) * step
        while gy <= y1:
            pt = xy((x0, gy))
            p.drawText(QRectF(frame.left() - 36, pt.y() - 7, 32, 14), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, f"{gy:g}")
            gy = round(gy + step, 6)
        p.setPen(QPen(QColor(t["border_strong"]), 1))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawRect(frame)


class ArmorVisionCanvas(QWidget):
    """@brief NPU 装甲板四角点与 PnP 结果可视化画布：绘制原图、四角多边形及左上角实时帧率 HUD。"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(380, 290)
        self.dark = False
        self.image = None
        self.vision_record = None
        self.apriltag_record = None
        self.resource_record = None
        self.preview_arrivals = deque(maxlen=90)
        self.npu_arrivals = deque(maxlen=90)
        self.apriltag_arrivals = deque(maxlen=90)
        self.preview_fps = None
        self.npu_fps = None
        self.apriltag_fps = None
        self.board_cam_fps = None
        self.is_single_snapshot = False
        self.transport_mode = "纯遥测"
        self.stream_kbps = 0.0

    def set_theme(self, dark):
        self.dark = bool(dark)
        self.update()

    @staticmethod
    def _calc_fps(stamps, now_t):
        while stamps and now_t - stamps[0] > 2.0:
            stamps.popleft()
        if len(stamps) < 2:
            return None
        span = stamps[-1] - stamps[0]
        return (len(stamps) - 1) / span if span >= 0.15 else None

    def set_image(self, image, *, board_cam_fps=None, single_shot=False, stream_kbps=None, transport_mode=None):
        self.image = image if (image is not None and not image.isNull()) else None
        self.is_single_snapshot = bool(single_shot)
        if stream_kbps is not None:
            self.stream_kbps = float(stream_kbps)
        if transport_mode is not None:
            self.transport_mode = str(transport_mode)
        if board_cam_fps is not None and board_cam_fps > 0:
            self.board_cam_fps = float(board_cam_fps)
        if single_shot:
            self.preview_arrivals.clear()
            self.preview_fps = None
        elif self.image is not None:
            now_t = time.monotonic()
            self.preview_arrivals.append(now_t)
            self.preview_fps = self._calc_fps(self.preview_arrivals, now_t)
        self.update()

    def set_preview_paused(self, mode_text="纯遥测"):
        self.image = None
        self.preview_arrivals.clear()
        self.preview_fps = None
        self.stream_kbps = 0.0
        self.is_single_snapshot = False
        self.transport_mode = mode_text
        self.update()

    def set_vision(self, record, *, track_rate=True):
        self.vision_record = record
        if track_rate and record is not None:
            now_t = time.monotonic()
            self.npu_arrivals.append(now_t)
            self.npu_fps = self._calc_fps(self.npu_arrivals, now_t)
        self.update()

    def set_apriltag(self, record, *, track_rate=True):
        self.apriltag_record = record
        if track_rate and record is not None:
            now_t = time.monotonic()
            self.apriltag_arrivals.append(now_t)
            self.apriltag_fps = self._calc_fps(self.apriltag_arrivals, now_t)
        self.update()

    def set_resource_status(self, record):
        self.resource_record = record
        if isinstance(record, dict):
            if not record.get("armor_enabled", True):
                self.npu_arrivals.clear()
                self.npu_fps = 0.0
                self.vision_record = None
            if not record.get("apriltag_enabled", True):
                self.apriltag_arrivals.clear()
                self.apriltag_fps = 0.0
                self.apriltag_record = None
        self.update()

    def reset_state(self):
        self.image = None
        self.vision_record = None
        self.apriltag_record = None
        self.resource_record = None
        self.preview_arrivals.clear()
        self.npu_arrivals.clear()
        self.apriltag_arrivals.clear()
        self.preview_fps = None
        self.npu_fps = None
        self.apriltag_fps = None
        self.board_cam_fps = None
        self.is_single_snapshot = False
        self.transport_mode = "纯遥测"
        self.stream_kbps = 0.0
        self.update()

    def paintEvent(self, _event):
        t = theme.tokens(self.dark)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor(t["surface_sunken"]))

        disp_w, disp_h = 640, 480
        if self.image is not None:
            disp_w, disp_h = self.image.width(), self.image.height()
        else:
            for record in (self.vision_record, self.apriltag_record):
                size = record.get("image_size") if record else None
                if isinstance(size, (list, tuple)) and len(size) == 2 and size[0] > 0 and size[1] > 0:
                    disp_w, disp_h = int(size[0]), int(size[1])
                    break

        pad = 10
        scale = min(
            max(1.0, self.width() - 2 * pad) / disp_w,
            max(1.0, self.height() - 2 * pad) / disp_h,
        )
        vw, vh = disp_w * scale, disp_h * scale
        vx = (self.width() - vw) * 0.5
        vy = (self.height() - vh) * 0.5
        viewport = QRectF(vx, vy, vw, vh)

        clip = QPainterPath()
        clip.addRoundedRect(viewport, 8.0, 8.0)
        p.save()
        p.setClipPath(clip)
        if self.image is not None:
            p.drawImage(viewport, self.image)
        else:
            bg_grad = QRadialGradient(viewport.center(), max(vw, vh) * 0.72)
            if self.dark:
                bg_grad.setColorAt(0.0, QColor("#1a2538"))
                bg_grad.setColorAt(1.0, QColor("#0d1320"))
            else:
                bg_grad.setColorAt(0.0, QColor("#253449"))
                bg_grad.setColorAt(1.0, QColor("#151e2c"))
            p.fillRect(viewport, bg_grad)
            p.setPen(QPen(QColor(255, 255, 255, 28), 1, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(vx + vw * 0.5, vy), QPointF(vx + vw * 0.5, vy + vh))
            p.drawLine(QPointF(vx, vy + vh * 0.5), QPointF(vx + vw, vy + vh * 0.5))
            # 四角光学取景框标线
            arm = min(18.0, min(vw, vh) * 0.08)
            inset = 12.0
            bracket_col = QColor(t["accent"])
            bracket_col.setAlpha(135)
            p.setPen(QPen(bracket_col, 1.8))
            for bx, by, dx, dy in (
                (vx + vw - inset, vy + inset, -1, 1),
                (vx + inset, vy + vh - inset, 1, -1),
                (vx + vw - inset, vy + vh - inset, -1, -1),
            ):
                p.drawLine(QPointF(bx, by), QPointF(bx + dx * arm, by))
                p.drawLine(QPointF(bx, by), QPointF(bx, by + dy * arm))

        # 1. 绘制所有候选装甲板四角多边形与角点编号 0(LB)-1(LT)-2(RT)-3(RB)
        if self.vision_record:
            v_sz = self.vision_record.get("image_size") or [640, 480]
            vw_ref, vh_ref = int(v_sz[0]), int(v_sz[1])
            candidates = self.vision_record.get("candidates") or []
            if not candidates and isinstance(self.vision_record.get("corners_px"), list):
                candidates = [
                    {
                        "class_id": self.vision_record.get("class_id", -1),
                        "color_id": self.vision_record.get("color_id", -1),
                        "score": self.vision_record.get("score", 0.0),
                        "corners_px": self.vision_record["corners_px"],
                    }
                ]
            selected_corners = self.vision_record.get("corners_px")
            for cand in candidates:
                corners = cand.get("corners_px")
                if not isinstance(corners, list) or len(corners) != 4:
                    continue
                pts = [map_inference_point_to_viewport(pt[0], pt[1], vw_ref, vh_ref, vx, vy, vw, vh) for pt in corners]
                cid = int(cand.get("color_id", -1))
                cname, chex = ARMOR_COLOR_NAMES.get(cid, ("未知", "#f59e0b"))
                cls_id = int(cand.get("class_id", -1))
                cls_label = (
                    ARMOR_CLASS_NAMES[cls_id]
                    if 0 <= cls_id < len(ARMOR_CLASS_NAMES)
                    else f"类别{cls_id}"
                )
                is_selected = selected_corners == corners
                poly_color = QColor("#22c55e" if is_selected else chex)
                p.setPen(QPen(poly_color, 2.5 if is_selected else 1.8))
                p.setBrush(QColor(poly_color.red(), poly_color.green(), poly_color.blue(), 42))
                p.drawPolygon(QPolygonF(pts))

                p.setFont(QFont("Microsoft YaHei UI", 8, QFont.Weight.Bold))
                for k_idx, spt in enumerate(pts):
                    p.setPen(Qt.PenStyle.NoPen)
                    p.setBrush(QColor("#facc15" if k_idx == 0 else chex))
                    p.drawEllipse(spt, 3.5, 3.5)
                    p.setPen(QColor("#ffffff"))
                    p.drawText(QPointF(spt.x() + 5, spt.y() - 4), str(k_idx))

                top_pt = min(pts, key=lambda q: q.y())
                tag = f"{cname}·{cls_label} {float(cand.get('score', 0.0)):.2f}"
                if is_selected and self.vision_record.get("pnp_valid"):
                    cam = self.vision_record.get("camera_rdf_m", [0, 0, 0])
                    tag += f" | Z={cam[2]:.2f}m"
                p.setFont(QFont("Microsoft YaHei UI", 9, QFont.Weight.DemiBold))
                metrics = p.fontMetrics()
                tw = metrics.horizontalAdvance(tag) + 12
                box = QRectF(
                    max(vx + 2, min(vx + vw - tw - 2, top_pt.x() - 4)),
                    max(vy + 2, top_pt.y() - 24),
                    tw,
                    19,
                )
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(QColor(15, 23, 42, 215))
                p.drawRoundedRect(box, 4, 4)
                p.setPen(QColor("#f8fafc"))
                p.drawText(box, Qt.AlignmentFlag.AlignCenter, tag)
        elif self.image is None and not self.apriltag_record:
            p.setPen(QColor("#94a3b8"))
            p.setFont(QFont("Microsoft YaHei UI", 10))
            p.drawText(
                viewport,
                Qt.AlignmentFlag.AlignCenter,
                f"光学取景视窗 ({disp_w}×{disp_h})\n开启实时画面预览或点击“单帧实拍抓拍推理”",
            )

        # 1b. 叠画 AprilTag 四角边框、顶边方向指示、ID、姿态角与校准状态
        if self.apriltag_record:
            t_sz = self.apriltag_record.get("image_size") or [640, 480]
            tw_ref, th_ref = int(t_sz[0]), int(t_sz[1])
            t_cands = self.apriltag_record.get("candidates") or []
            if not t_cands and isinstance(self.apriltag_record.get("corners_px"), list):
                t_cands = [
                    {
                        "tag_id": self.apriltag_record.get("tag_id", -1),
                        "decision_margin": self.apriltag_record.get("decision_margin", 0.0),
                        "corners_px": self.apriltag_record["corners_px"],
                    }
                ]
            sel_tag_corners = self.apriltag_record.get("corners_px")
            accepted = bool(self.apriltag_record.get("accepted"))
            cal_mode = str(self.apriltag_record.get("calibration_mode", "none"))
            mode_label = APRILTAG_MODE_LABELS.get(cal_mode, cal_mode)

            for t_cand in t_cands:
                corners = t_cand.get("corners_px")
                if not isinstance(corners, list) or len(corners) != 4:
                    continue
                pts = [map_inference_point_to_viewport(pt[0], pt[1], tw_ref, th_ref, vx, vy, vw, vh) for pt in corners]
                is_sel = sel_tag_corners == corners
                if is_sel and accepted:
                    t_hex = "#06b6d4"
                elif is_sel and cal_mode == "bench_observe":
                    t_hex = "#a855f7"
                else:
                    t_hex = "#f97316"
                t_col = QColor(t_hex)
                p.setPen(QPen(t_col, 2.6 if is_sel else 1.8))
                p.setBrush(QColor(t_col.red(), t_col.green(), t_col.blue(), 38))
                p.drawPolygon(QPolygonF(pts))

                # 高亮标签顶边 (角点 3 左上 -> 角点 2 右上) 以直观核对正反旋转方向
                p.setPen(QPen(QColor("#facc15"), 3.2))
                p.drawLine(pts[3], pts[2])

                p.setFont(QFont("Consolas", 8, QFont.Weight.Bold))
                for k_idx, spt in enumerate(pts):
                    p.setPen(Qt.PenStyle.NoPen)
                    p.setBrush(QColor("#facc15" if k_idx == 3 else t_hex))
                    p.drawEllipse(spt, 3.2, 3.2)
                    p.setPen(QColor("#e2e8f0"))
                    p.drawText(QPointF(spt.x() + 4, spt.y() + 10), f"T{k_idx}")

                tid = int(t_cand.get("tag_id", -1))
                badge = f"AprilTag #{tid}"
                if is_sel and "yaw_obs_deg" in self.apriltag_record:
                    yaw_d = float(self.apriltag_record.get("yaw_obs_deg", 0.0))
                    cam_z = float((self.apriltag_record.get("camera_rdf_m") or [0, 0, 0])[2])
                    badge += f" | Yaw={yaw_d:+.1f}° Z={cam_z:.2f}m | {mode_label}"
                elif is_sel and self.apriltag_record.get("reject_reason"):
                    badge += f" | {self.apriltag_record['reject_reason']}"
                bot_pt = max(pts, key=lambda q: q.y())
                p.setFont(QFont("Microsoft YaHei UI", 8, QFont.Weight.DemiBold))
                bw = p.fontMetrics().horizontalAdvance(badge) + 12
                b_rect = QRectF(
                    max(vx + 2, min(vx + vw - bw - 2, bot_pt.x() - bw * 0.4)),
                    min(vy + vh - 21, bot_pt.y() + 6),
                    bw,
                    19,
                )
                p.setPen(QPen(t_col, 1.0))
                p.setBrush(QColor(15, 23, 42, 222))
                p.drawRoundedRect(b_rect, 4, 4)
                p.setPen(QColor("#f8fafc"))
                p.drawText(b_rect, Qt.AlignmentFlag.AlignCenter, badge)

        # 2. 在画面左上角绘制实时算力分配策略、FPS 与推理耗时 HUD 浮层
        now_mono = time.monotonic()
        hud_lines = []
        if isinstance(self.resource_record, dict):
            preset_key = str(self.resource_record.get("preset", "custom"))
            preset_name = VISION_PRESET_SPECS.get(preset_key, {}).get("label", preset_key)
            pct = float(self.resource_record.get("armor_share_pct", 50.0))
            hud_lines.append((f"算力策略: {preset_name} (装甲板 {pct:.0f}%)", "#fde047"))

        if self.preview_fps is not None and self.image is not None:
            cam_part = f" · 采集{self.board_cam_fps:.0f}Hz" if self.board_cam_fps else ""
            hud_lines.append((
                f"视频预览: {self.preview_fps:4.1f} FPS · {disp_w}×{disp_h} · "
                f"{self.transport_mode} · {self.stream_kbps:5.1f} KB/s{cam_part}",
                "#4ade80" if self.preview_fps >= 18.0 else "#fbbf24",
            ))
        elif self.image is not None and self.is_single_snapshot:
            hud_lines.append((f"单帧抓拍 ({disp_w}×{disp_h})", "#93c5fd"))
        else:
            hud_lines.append((f"视频预览: 已关闭 ({self.transport_mode} · 0.0 KB/s)", "#94a3b8"))

        armor_off = isinstance(self.resource_record, dict) and not self.resource_record.get("armor_enabled", True)
        live_npu_fps = self._calc_fps(self.npu_arrivals, now_mono) if self.npu_arrivals else None
        if armor_off and not self.is_single_snapshot:
            hud_lines.append(("NPU 装甲板: 已暂停 (0.0 FPS)", "#94a3b8"))
        elif live_npu_fps is not None:
            self.npu_fps = live_npu_fps
            c_ms = float(self.vision_record.get("compute_ms", -1.0)) if self.vision_record else -1.0
            ms_part = f" ({c_ms:.1f} ms)" if c_ms >= 0 else ""
            hud_lines.append((f"NPU 装甲板: {live_npu_fps:4.1f} FPS{ms_part}", "#38bdf8"))
        elif self.vision_record and float(self.vision_record.get("compute_ms", -1.0)) >= 0:
            c_ms = float(self.vision_record["compute_ms"])
            hud_lines.append((f"单帧 NPU 耗时: {c_ms:.1f} ms", "#38bdf8"))

        tag_off = isinstance(self.resource_record, dict) and not self.resource_record.get("apriltag_enabled", True)
        live_tag_fps = self._calc_fps(self.apriltag_arrivals, now_mono) if self.apriltag_arrivals else None
        if tag_off and not self.is_single_snapshot:
            hud_lines.append(("AprilTag: 已暂停 (0.0 FPS)", "#94a3b8"))
        elif live_tag_fps is not None:
            self.apriltag_fps = live_tag_fps
            t_ms = float(self.apriltag_record.get("compute_ms", -1.0)) if self.apriltag_record else -1.0
            tms_part = f" ({t_ms:.1f} ms)" if t_ms >= 0 else ""
            hud_lines.append((f"AprilTag: {live_tag_fps:4.1f} FPS{tms_part}", "#c084fc"))
        elif self.apriltag_record and float(self.apriltag_record.get("compute_ms", -1.0)) >= 0:
            t_ms = float(self.apriltag_record["compute_ms"])
            hud_lines.append((f"单帧 AprilTag 耗时: {t_ms:.1f} ms", "#c084fc"))

        if hud_lines:
            p.setFont(QFont("Consolas", 9, QFont.Weight.Bold))
            fm = p.fontMetrics()
            max_w = max(fm.horizontalAdvance(line_txt) for line_txt, _ in hud_lines)
            line_h = fm.height() + 3
            hud_rect = QRectF(vx + 8, vy + 8, max_w + 18, len(hud_lines) * line_h + 10)
            p.setPen(QPen(QColor(255, 255, 255, 45), 1))
            p.setBrush(QColor(15, 23, 42, 200))
            p.drawRoundedRect(hud_rect, 6, 6)
            for idx, (line_txt, color_hex) in enumerate(hud_lines):
                p.setPen(QColor(color_hex))
                p.drawText(
                    QRectF(hud_rect.left() + 9, hud_rect.top() + 5 + idx * line_h, max_w + 4, line_h),
                    Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                    line_txt,
                )

        p.restore()
        p.setPen(QPen(QColor(t["border_strong"]), 1.2))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawRoundedRect(viewport, 8.0, 8.0)


class OnboardWorker(Worker):
    """@brief 通过 SSH（有线 USB 或无线 Wi-Fi）在板端部署运行 drone-onboard 或抓拍一帧 TPU 视觉画框。"""

    host_key = Signal(str, str)
    snapshot_ready = Signal(QImage, dict)
    live_frame_ready = Signal(QImage, float)
    preview_stats = Signal(QImage, float, float, str)

    def __init__(
        self, root, settings, password, action, config_path, initial_vision_resource=None,
        preview_profile="off", preview_enabled=False, preview_port=DEFAULT_PREVIEW_PORT, ssh_fallback=False,
    ):
        super().__init__()
        self.root = Path(root)
        self.settings = settings
        self.password = password
        self.action = action
        self.config_path = Path(config_path)
        self.initial_vision_resource = dict(initial_vision_resource) if initial_vision_resource else None
        self.preview_profile = preview_profile
        self.preview_port = int(preview_port)
        self.ssh_fallback = bool(ssh_fallback)
        self.cmd_queue = queue.Queue()
        self.known_hosts = self.root / "config" / "known_hosts"
        self.key_event = threading.Event()
        self.key_decision = None
        self._want_preview = threading.Event()
        self._grab_once = threading.Event()
        self._grab_deadline = None
        self._preview_socket = None
        self._preview_connecting = False
        self._preview_last_rx = 0.0
        self._preview_retry_at = 0.0
        self._preview_buf = bytearray()
        self._preview_samples = deque()
        self._preview_bytes = 0
        self._camera_pid = None
        self._camera_stderr = b""
        self.set_preview_enabled(preview_enabled)

    def set_preview_enabled(self, enabled: bool):
        if enabled:
            self._want_preview.set()
        else:
            self._want_preview.clear()

    def request_live_grab_once(self):
        self._grab_once.set()

    def _start_live_camera(self, client, output_path=None):
        profile = PREVIEW_PROFILES.get(self.preview_profile, PREVIEW_PROFILES["off"])
        args = [
            REMOTE_CAMERA_BINARY, "--shm-name", DEFAULT_CAMERA_SHM_NAME, "--fps", "30",
        ]
        if output_path:
            args.extend(("--output", output_path))
        if not self.ssh_fallback:
            args.extend(("--preview-listen", str(self.preview_port)))
        args.extend((
            "--preview-width", str(profile["width"]),
            "--preview-height", str(profile["height"]),
            "--preview-fps", str(profile["fps"]),
            "--jpeg-quality", str(profile["quality"]),
        ))
        if self.ssh_fallback:
            args.extend(("--jpeg-fd", "3"))
        redirect = "3>&1 1>&2" if self.ssh_fallback else "1>&2"
        command = f"echo CAMPID:$$ >&2; exec env LD_LIBRARY_PATH={BOARD_MMF_LD_PATH} {shlex.join(args)} {redirect}"
        channel = client.get_transport().open_session(timeout=8)
        try:
            channel.exec_command(command)
        except Exception:
            channel.close()
            raise
        return channel

    def _clear_preview_data(self):
        self._preview_buf.clear()
        self._preview_samples.clear()
        self._preview_bytes = 0

    def _close_preview_socket(self):
        if self._preview_socket is not None:
            self._preview_socket.close()
            self._preview_socket = None
        self._preview_connecting = False
        self._clear_preview_data()

    def _consume_preview_bytes(self, data, now):
        self._preview_buf.extend(data)
        self._preview_samples.append((now, len(data)))
        self._preview_bytes += len(data)
        while self._preview_samples and now - self._preview_samples[0][0] >= 1.0:
            _, old_bytes = self._preview_samples.popleft()
            self._preview_bytes -= old_bytes

        frames = extract_djpg_frames(self._preview_buf)
        grabbing = not self.ssh_fallback and self._grab_once.is_set()
        for payload, _, board_cam_fps in frames if grabbing else reversed(frames):
            image = QImage.fromData(payload, "JPG")
            if image.isNull():
                continue
            if grabbing:
                self._grab_once.clear()
                self._grab_deadline = None
                if not self._want_preview.is_set():
                    self._close_preview_socket()
                self.snapshot_ready.emit(image, {})
            if self._want_preview.is_set():
                transport_mode = "SSH回退" if self.ssh_fallback else "TCP直连"
                self.preview_stats.emit(image, board_cam_fps, self._preview_bytes / 1024.0, transport_mode)
                self.live_frame_ready.emit(image, board_cam_fps)
            break

    def _poll_tcp_preview(self, now):
        if self._grab_once.is_set():
            if self._grab_deadline is None:
                self._grab_deadline = now + 5.0
            elif now >= self._grab_deadline:
                self._grab_once.clear()
                self._grab_deadline = None
                self.message.emit("[相机] 5 秒内未收到抓拍画面，请检查预览端口。")
        if not self._want_preview.is_set() and not self._grab_once.is_set():
            if self._preview_socket is not None:
                self._close_preview_socket()
                self.preview_stats.emit(QImage(), 0.0, 0.0, "纯遥测")
            self._preview_retry_at = 0.0
            return False

        try:
            if self._preview_socket is None:
                if now < self._preview_retry_at:
                    return False
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self._preview_socket = sock
                sock.setblocking(False)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                status = sock.connect_ex((self.settings["host"].strip(), self.preview_port))
                if status not in (
                    0, errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY,
                    getattr(errno, "WSAEWOULDBLOCK", errno.EWOULDBLOCK),
                    getattr(errno, "WSAEINPROGRESS", errno.EINPROGRESS),
                    getattr(errno, "WSAEALREADY", errno.EALREADY),
                ):
                    raise OSError(status, "无法连接预览端口")
                self._preview_connecting = status != 0
                self._preview_last_rx = now
            sock = self._preview_socket
            if now - self._preview_last_rx >= 5.0:
                raise TimeoutError("预览接收超时")
            if self._preview_connecting:
                _, writable, exceptional = select.select([], [sock], [sock], 0)
                if not writable and not exceptional:
                    return False
                status = sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
                if status or exceptional:
                    raise OSError(status, "无法连接预览端口")
                self._preview_connecting = False
            try:
                data = sock.recv(65536)
            except BlockingIOError:
                return False
            if not data:
                raise ConnectionError("预览连接已断开")
        except OSError:
            had_stream = bool(self._preview_samples)
            self._close_preview_socket()
            self._preview_retry_at = now + 0.5
            if had_stream and self._want_preview.is_set():
                self.preview_stats.emit(QImage(), 0.0, 0.0, "TCP直连")
            return False

        self._preview_last_rx = now
        self._consume_preview_bytes(data, now)
        return True

    def _poll_live_camera(self, channel):
        received = False
        if channel.recv_stderr_ready():
            self._camera_stderr += channel.recv_stderr(16384)
            received = True
            while b"\n" in self._camera_stderr:
                line, self._camera_stderr = self._camera_stderr.split(b"\n", 1)
                if line.startswith(b"CAMPID:"):
                    self._camera_pid = int(line.split(b":", 1)[1])
                elif line.strip():
                    self.message.emit("[相机] " + line.decode("utf-8", "replace").strip())

        now = time.monotonic()
        if channel.recv_ready():
            data = channel.recv(65536)
            received = received or bool(data)
            if self.ssh_fallback and self._want_preview.is_set():
                self._consume_preview_bytes(data, now)
        if not self.ssh_fallback:
            received = self._poll_tcp_preview(now) or received
        elif not self._want_preview.is_set():
            self._clear_preview_data()
        return received

    def _stop_live_camera(self, client, channel):
        self._close_preview_socket()
        if channel is None:
            return
        if self._camera_pid is not None and not channel.exit_status_ready():
            try:
                _, output, _ = client.exec_command(f"kill -TERM {self._camera_pid} 2>/dev/null || true", timeout=4)
                output.channel.recv_exit_status()
            except Exception:
                pass
        channel.close()

    def send_command(self, payload):
        """线程安全地向正在运行的板端 drone-onboard 进程排入一条单行 JSON 热控制指令。"""
        if not isinstance(payload, dict):
            return False
        raw = (json.dumps(payload, ensure_ascii=False) + "\n").encode("utf-8")
        self.cmd_queue.put(raw)
        return True

    def _flush_pending_commands(self, ch):
        if ch is None or ch.closed or ch.exit_status_ready():
            return
        while True:
            try:
                raw = self.cmd_queue.get_nowait()
            except queue.Empty:
                break
            try:
                ch.sendall(raw)
            except Exception as exc:
                self.message.emit(f"[提示] 热指令下发失败：{exc}")
                break

    def answer_key(self, decision):
        self.key_decision = bool(decision)
        self.key_event.set()

    def _connect(self):
        pwd = self.password
        self.password = ""
        return connect_nano_ssh(
            self.root,
            self.settings["host"].strip(),
            port=int(self.settings["port"]),
            user=self.settings["user"].strip() or "root",
            password=pwd,
            missing_host_key_policy=InteractiveHostKey(self),
            timeout=8,
            auth_timeout=10,
            banner_timeout=10,
            keepalive_s=10,
            ssh_client_factory=paramiko.SSHClient,
        )

    def _stop_stale_remote(self, client):
        _, out, _ = client.exec_command("killall -TERM drone-onboard drone-camera 2>/dev/null || true; sleep 0.3", timeout=5)
        out.channel.recv_exit_status()

    def _ensure_deployed(self, client, force=False):
        self._stop_stale_remote(client)
        if not ONBOARD_BINARY_PATH.exists():
            raise RuntimeError(f"缺少交叉编译产物：{ONBOARD_BINARY_PATH}，请先运行 onboard 编译任务。")
        if not force:
            expected = hashlib.sha256(ONBOARD_BINARY_PATH.read_bytes()).hexdigest()
            cam_ok = True
            if CAMERA_BINARY_PATH.exists():
                cam_expected = hashlib.sha256(CAMERA_BINARY_PATH.read_bytes()).hexdigest()
                _, c_out, _ = client.exec_command(f"sha256sum {shlex.quote(REMOTE_CAMERA_BINARY)} 2>/dev/null || true", timeout=6)
                c_sum = c_out.read().decode("utf-8", "replace").split()
                cam_ok = bool(c_sum and c_sum[0] == cam_expected)
            _, stdout, _ = client.exec_command(f"sha256sum {shlex.quote(REMOTE_ONBOARD_BINARY)} 2>/dev/null || true", timeout=6)
            remote_sum = stdout.read().decode("utf-8", "replace").split()
            if cam_ok and remote_sum and remote_sum[0] == expected:
                return
        self.message.emit("正在向 Nano 上传并校验真机视觉与定位程序…")
        deploy_binary(client, persist=False, program="onboard")

    def _prepare_live_vision_config(self, client, frame_path=DEFAULT_CAMERA_SHM_URI):
        raw_cfg = json.loads(self.config_path.read_text(encoding="utf-8"))
        vis_cfg = dict(raw_cfg.get("vision") or {})
        find_cmd = (
            "model=$(find /root -name 'candidate-c.cvimodel' 2>/dev/null | head -n 1); "
            "if [ -z \"$model\" ]; then model=$(find /root -name '*.cvimodel' 2>/dev/null | head -n 1); fi; "
            "frame=$(find /root/codex-bench -name 'frame_*.ppm' 2>/dev/null | sort | head -n 1); "
            "if [ -z \"$frame\" ]; then frame=$(find /root -name '*.ppm' 2>/dev/null | sort | head -n 1); fi; "
            "echo \"MODEL=$model\"; echo \"FALLBACK_FRAME=$frame\""
        )
        _, stdout, _ = client.exec_command(find_cmd, timeout=10)
        found = {}
        for line in stdout.read().decode("utf-8", "replace").splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                found[k.strip()] = v.strip()

        model_path = vis_cfg.get("model_path") or found.get("MODEL", "")
        if not model_path or model_path.startswith("/root/models/"):
            if found.get("MODEL"):
                model_path = found["MODEL"]
        if not model_path:
            raise RuntimeError("板端未找到 .cvimodel 模型文件，请检查模型部署路径。")

        if "fx_px" not in vis_cfg:
            base_vis = json.loads(
                (self.root / "onboard" / "config" / "onboard_vision_example.json").read_text(encoding="utf-8")
            )["vision"]
            base_vis.update(vis_cfg)
            vis_cfg = base_vis
        vis_cfg["enabled"] = True
        vis_cfg["frame_path"] = frame_path
        vis_cfg["poll_interval_us"] = 4000
        vis_cfg["model_path"] = model_path
        vis_cfg["library_path"] = "/usr/bin/lib/libcviruntime.so"
        vis_cfg["my_color"] = 2
        raw_cfg["vision"] = vis_cfg

        atag_cfg = dict(raw_cfg.get("apriltag") or {})
        if not atag_cfg:
            base_example = json.loads(
                (self.root / "onboard" / "config" / "onboard_vision_example.json").read_text(encoding="utf-8")
            )
            atag_cfg = dict(base_example.get("apriltag") or {})
        atag_cfg["enabled"] = True
        atag_cfg.setdefault("family", "tag36h11")
        atag_cfg.setdefault("quad_decimate", 2.0)
        atag_cfg.setdefault("nthreads", 1)
        atag_cfg.setdefault("refine_edges", True)
        atag_cfg["pre_takeoff_hz"] = float(atag_cfg.get("pre_takeoff_hz", 10.0) or 10.0)
        raw_cfg["apriltag"] = atag_cfg
        if self.initial_vision_resource:
            res_init = {k: v for k, v in self.initial_vision_resource.items() if k not in ("cmd", "source")}
            raw_cfg["vision_resource"] = res_init
        return raw_cfg, found.get("FALLBACK_FRAME", "")

    def _run_vision_snapshot(self, client):
        self._ensure_deployed(client, force=False)
        live_ppm = "/tmp/drone-lab/latest_camera.ppm"
        raw_cfg, fallback_frame = self._prepare_live_vision_config(client, frame_path=live_ppm)

        _, s_out, _ = client.exec_command("mkdir -p /tmp/drone-lab", timeout=5)
        s_out.channel.recv_exit_status()

        frame_path = ""
        _, cam_chk, _ = client.exec_command(f"test -x {shlex.quote(REMOTE_CAMERA_BINARY)}", timeout=5)
        if cam_chk.channel.recv_exit_status() == 0:
            self.message.emit("正在从板载 MIPI 摄像头 (GC4653) 抓取实拍图像…")
            cap_cmd = f"LD_LIBRARY_PATH={BOARD_MMF_LD_PATH} {shlex.quote(REMOTE_CAMERA_BINARY)} --once --output {live_ppm}"
            _, c_out, c_err = client.exec_command(cap_cmd, timeout=15)
            if c_out.channel.recv_exit_status() == 0:
                frame_path = live_ppm
            else:
                err_msg = c_err.read().decode("utf-8", "replace").strip()
                self.message.emit(f"[提示] 物理摄像头抓拍未成功，回退使用板端离线测试图：{err_msg[:120]}")

        if not frame_path:
            frame_path = fallback_frame
        if not frame_path:
            raise RuntimeError("未检测到物理摄像头画面，且板端无测试 .ppm 图像。")

        remote_cfg = "/tmp/drone-lab/gui_vision_snapshot.json"
        with client.open_sftp() as sftp:
            sftp.get_channel().settimeout(20)
            with sftp.open(remote_cfg, "wb") as handle:
                handle.write(json.dumps(raw_cfg, ensure_ascii=False, indent=2).encode("utf-8"))
            with sftp.open(frame_path, "rb") as img_handle:
                ppm_bytes = img_handle.read()

        qimg = QImage.fromData(ppm_bytes)
        if qimg.isNull():
            raise RuntimeError(f"无法解码板端 PPM 图像：{frame_path}")

        cmd = (
            f"LD_LIBRARY_PATH={BOARD_LD_PATH} "
            + shlex.join([REMOTE_ONBOARD_BINARY, "--config", remote_cfg, "--vision-self-test", frame_path])
        )
        self.message.emit(f"正在板端硬件 TPU 执行推理与四角点 PnP：{frame_path}")
        _, stdout, stderr = client.exec_command(cmd, timeout=25)
        code = stdout.channel.recv_exit_status()
        out_text = stdout.read().decode("utf-8", "replace").strip()
        err_text = stderr.read().decode("utf-8", "replace").strip()
        try:
            client.exec_command(f"rm -f {shlex.quote(remote_cfg)}", timeout=4)
        except Exception:
            pass
        if code != 0:
            raise RuntimeError(f"板端视觉自检退出码 {code}：{err_text}")
        vis_record = {}
        tag_record = None
        for line in out_text.splitlines():
            if line.strip().startswith("{"):
                parsed = json.loads(line)
                if parsed.get("type") == "vision":
                    vis_record = parsed
                elif parsed.get("type") == "apriltag":
                    tag_record = parsed
        if not vis_record:
            raise RuntimeError("板端未输出有效的 vision JSON 记录。")
        self.snapshot_ready.emit(qimg, vis_record)
        self.record.emit(vis_record)
        if tag_record is not None:
            self.record.emit(tag_record)
        src_tag = "MIPI 摄像头实拍" if frame_path == live_ppm else f"离线图 {Path(frame_path).name}"
        self.message.emit(
            f"{src_tag} + TPU 推理完成：检出 {vis_record.get('detections', 0)} 个 · "
            f"耗时 {vis_record.get('compute_ms', 0.0):.1f}+{vis_record.get('pnp_ms', 0.0):.1f} ms"
        )

    def _run_vision_live_stream(self, client):
        """通过共享内存向视觉任务送帧，通过独立连接按需接收 JPEG 预览。"""
        self._ensure_deployed(client, force=False)
        raw_cfg, _ = self._prepare_live_vision_config(client)
        remote_cfg = "/tmp/drone-lab/gui_vision_live.json"

        _, s_out, _ = client.exec_command("mkdir -p /tmp/drone-lab", timeout=5)
        s_out.channel.recv_exit_status()

        with client.open_sftp() as sftp:
            sftp.get_channel().settimeout(10)
            with sftp.open(remote_cfg, "wb") as handle:
                handle.write(json.dumps(raw_cfg, ensure_ascii=False, indent=2).encode("utf-8"))

        cam_ch, vis_ch = None, None
        vis_pid = None
        vis_out, vis_err = b"", b""

        try:
            cam_ch = self._start_live_camera(client)
            vis_ch = client.get_transport().open_session(timeout=8)
            vis_ch.exec_command(
                f"echo VISPID:$$ >&2; exec env LD_LIBRARY_PATH={BOARD_LD_PATH} "
                f"{shlex.join([REMOTE_ONBOARD_BINARY, '--config', remote_cfg, '--vision-live'])}"
            )
            self.message.emit("已启动板载相机与实时视觉，正在接收视觉遥测…")
            last_rx = time.monotonic()
            expect_observations = True
            while not self.stop_event.is_set():
                if not client.get_transport().is_active():
                    raise RuntimeError("SSH 连接已断开")
                if self._poll_live_camera(cam_ch):
                    last_rx = time.monotonic()
                self._flush_pending_commands(vis_ch)

                if vis_ch.recv_ready():
                    vis_out += vis_ch.recv(32768)
                    last_rx = time.monotonic()
                    while b"\n" in vis_out:
                        line, vis_out = vis_out.split(b"\n", 1)
                        if line.strip().startswith(b"{"):
                            record = json.loads(line.decode("utf-8", "replace"))
                            if record.get("type") == "vision_resource":
                                expect_observations = record.get("armor_enabled", True) or record.get("apriltag_enabled", True)
                            self.record.emit(record)

                if vis_ch.recv_stderr_ready():
                    vis_err += vis_ch.recv_stderr(16384)
                    last_rx = time.monotonic()
                    while b"\n" in vis_err:
                        line, vis_err = vis_err.split(b"\n", 1)
                        if line.startswith(b"VISPID:"):
                            vis_pid = int(line.split(b":", 1)[1])
                        else:
                            txt = line.decode("utf-8", "replace").strip()
                            if txt:
                                self.message.emit(f"[TPU] {txt}")

                if cam_ch.exit_status_ready() and not cam_ch.recv_ready():
                    code = cam_ch.recv_exit_status()
                    if code != 0 and not self.stop_event.is_set():
                        raise RuntimeError(f"板端相机进程退出 (状态码 {code})，请检查摄像头排线连接。")
                    break
                if vis_ch.exit_status_ready() and not vis_ch.recv_ready():
                    code = vis_ch.recv_exit_status()
                    if code != 0 and not self.stop_event.is_set():
                        raise RuntimeError(f"板端 TPU 进程退出 (状态码 {code})。")
                    break
                if expect_observations and time.monotonic() - last_rx > 15.0:
                    raise RuntimeError("连续 15 秒未收到相机或 TPU 数据，请检查连接。")
                time.sleep(0.003)
        finally:
            self._stop_live_camera(client, cam_ch)
            try:
                kill_cmd = f"kill -TERM {vis_pid} 2>/dev/null || true; " if vis_pid is not None else ""
                _, k_out, _ = client.exec_command(kill_cmd + f"rm -f {shlex.quote(remote_cfg)}", timeout=5)
                k_out.channel.recv_exit_status()
            except Exception:
                pass
            if vis_ch is not None:
                vis_ch.close()

    def run(self):
        client = None
        channel = None
        cam_ch = None
        remote_pid = None
        try:
            client = self._connect()
            self.message.emit(f"已连接 Nano ({self.settings['host'].strip()})")
            if self.stop_event.is_set():
                return
            if self.action == "vision_snapshot":
                self._run_vision_snapshot(client)
                return
            if self.action == "vision_live":
                self._run_vision_live_stream(client)
                return

            self._ensure_deployed(client, force=True)
            remote_cfg = deploy_onboard_config(client, self.config_path)
            if self.stop_event.is_set():
                return

            raw_local = json.loads(self.config_path.read_text(encoding="utf-8"))
            vis_block = raw_local.get("vision") or {}
            atag_block = raw_local.get("apriltag") or {}
            if vis_block.get("enabled") or atag_block.get("enabled"):
                frame_path = (
                    vis_block.get("frame_path")
                    or atag_block.get("frame_path")
                    or DEFAULT_CAMERA_SHM_URI
                )
                output_path = None if frame_path.startswith("shm://") else frame_path
                cam_ch = self._start_live_camera(client, output_path=output_path)

            remote_cmd = (
                f"echo DRONELAB_PID:$$; exec env LD_LIBRARY_PATH={BOARD_LD_PATH} "
                + shlex.join([REMOTE_ONBOARD_BINARY, "--config", remote_cfg, "--stdout-log"])
            )
            channel = client.get_transport().open_session(timeout=8)
            channel.exec_command(remote_cmd)
            if self.initial_vision_resource:
                self.send_command(self.initial_vision_resource)
            self.message.emit("真机主控程序已启动，正在接收实时定位、ToF 与视觉观测流…")

            pending_out = b""
            pending_err = b""
            last_rx = time.monotonic()
            rx_timeout = 90.0

            while not self.stop_event.is_set():
                if not client.get_transport().is_active():
                    raise RuntimeError("SSH 连接已断开")
                if cam_ch is not None:
                    self._poll_live_camera(cam_ch)
                    if cam_ch.exit_status_ready() and not cam_ch.recv_ready() and not cam_ch.recv_stderr_ready():
                        code = cam_ch.recv_exit_status()
                        self._stop_live_camera(client, cam_ch)
                        cam_ch = None
                        self.preview_stats.emit(QImage(), 0.0, 0.0, "SSH回退" if self.ssh_fallback else "TCP直连")
                        self.message.emit(f"[相机] 板端相机进程退出（状态码 {code}）。")
                if cam_ch is None and self._grab_once.is_set():
                    self._grab_once.clear()
                    self.message.emit("[相机] 当前无相机采集进程，无法抓拍。")
                self._flush_pending_commands(channel)
                if channel.recv_ready():
                    pending_out += channel.recv(32768)
                    last_rx = time.monotonic()
                    while b"\n" in pending_out:
                        line, pending_out = pending_out.split(b"\n", 1)
                        if line.startswith(b"DRONELAB_PID:"):
                            remote_pid = int(line.split(b":", 1)[1])
                            continue
                        if line.strip():
                            rx_timeout = 15.0
                            self.record.emit(json.loads(line.decode("utf-8", "replace")))
                if channel.recv_stderr_ready():
                    pending_err += channel.recv_stderr(16384)
                    last_rx = time.monotonic()
                    while b"\n" in pending_err:
                        line, pending_err = pending_err.split(b"\n", 1)
                        txt = line.decode("utf-8", "replace").strip()
                        if txt:
                            self.message.emit(f"[板端] {txt}")
                if (
                    channel.exit_status_ready()
                    and not channel.recv_ready()
                    and not channel.recv_stderr_ready()
                ):
                    code = channel.recv_exit_status()
                    if pending_err.strip():
                        self.message.emit("[板端] " + pending_err.decode("utf-8", "replace").strip())
                    if code != 0:
                        raise RuntimeError(f"drone-onboard 退出，状态码 {code}（请检查上方传感器/飞控连接诊断）")
                    break
                if time.monotonic() - last_rx > rx_timeout:
                    raise RuntimeError(f"{int(rx_timeout)} 秒未收到板端输出，已断开；请检查 Wi-Fi/USB 链路。")
                time.sleep(0.01)
        except Exception as exc:
            self.failure.emit(f"真机调试错误：{exc}")
        finally:
            self.password = ""
            self._stop_live_camera(client, cam_ch)
            if channel is not None:
                if remote_pid is not None and not channel.exit_status_ready():
                    try:
                        _, out, _ = client.exec_command(f"kill -TERM {remote_pid} 2>/dev/null || true", timeout=4)
                        out.channel.recv_exit_status()
                    except Exception:
                        pass
                channel.close()
            if client is not None:
                client.close()


class OnboardPanel(QWidget):
    """@brief 真机定位（先验地图 + ToF 落点）与 NPU 视觉（四角点叠画 + PnP 3D 坐标）一体化调试页。"""

    def __init__(
        self, parent: QWidget | Path | str | None = None,
        credentials_provider=None, target_setter=None, scan_requester=None, *, root=None,
    ):
        if isinstance(parent, (Path, str)):
            root, parent = parent, None
        super().__init__(parent)
        self.root = Path(root) if root is not None else Path(__file__).resolve().parents[1]
        self.credentials_provider = credentials_provider
        self.target_setter = target_setter
        self.scan_requester = scan_requester
        self.worker = None
        self.discovery_worker = None
        self.local_ssh_override = None
        self.dark = False
        self.recording_handle = None
        self.recording_path = None
        self.recorded_count = 0

        outer = QVBoxLayout(self)
        outer.setContentsMargins(10, 8, 10, 8)
        outer.setSpacing(6)
        outer.addLayout(self._make_primary_bar())
        outer.addWidget(self._make_advanced_drawer())
        outer.addWidget(self._make_canvas_splitter(), 1)
        outer.addWidget(self._make_replay_host())
        outer.addLayout(self._make_log_bar())
        outer.addWidget(self.log_drawer)

        self._selected_resource_cmd = build_vision_resource_command(
            preset="balanced",
            auto_flight_policy=True,
            source="host_gui_init",
        )
        self.reload_arena(silent=True)
        self._seed_paired_targets()
        self.refresh_target_summary()
        self.apply_theme(False)
        apply_pointing_cursors(self)

    def _make_primary_bar(self):
        bar = QHBoxLayout()
        bar.setSpacing(6)
        self.mode_combo = QComboBox()
        self.mode_combo.setAccessibleName("调试模式")
        self.mode_combo.addItem("全栈主控", "stream")
        self.mode_combo.addItem("仅实时视觉", "vision_live")
        self.mode_combo.addItem("离线复盘", "replay")
        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        bar.addWidget(self.mode_combo)

        self.start_btn = QPushButton("▶ 启动")
        self.start_btn.setProperty("variant", "primary")
        self.start_btn.clicked.connect(self._start_selected_mode)
        bar.addWidget(self.start_btn)

        self.stop_btn = QPushButton("■ 停止")
        self.stop_btn.setProperty("variant", "danger")
        self.stop_btn.clicked.connect(self.stop_worker)
        bar.addWidget(self.stop_btn)

        self.live_cam_btn = QPushButton("启动实时视觉", self)
        self.live_cam_btn.clicked.connect(self.start_vision_live)
        self.live_cam_btn.hide()

        self.snap_btn = QPushButton("📷 抓拍")
        self.snap_btn.setToolTip("从板载相机抓拍一帧并查看推理结果。")
        self.snap_btn.clicked.connect(self.capture_vision_snapshot)
        bar.addWidget(self.snap_btn)

        self.record_btn = QPushButton("● 录制")
        self.record_btn.setToolTip("录制真机 JSONL 日志")
        self.record_btn.clicked.connect(self.toggle_recording)
        bar.addWidget(self.record_btn)

        self.advanced_btn = QPushButton("⚙ 参数与算力")
        self.advanced_btn.setCheckable(True)
        bar.addWidget(self.advanced_btn)

        bar.addStretch()
        self.target_badge = QLabel()
        self.target_badge.setObjectName("onboardTarget")
        self.target_badge.setTextFormat(Qt.TextFormat.PlainText)
        self.target_badge.setMaximumWidth(325)
        self.target_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        bar.addWidget(self.target_badge)
        return bar

    def _make_advanced_drawer(self):
        default_cfg = self.root / "onboard" / "config" / "onboard_vision_example.json"
        if not default_cfg.exists():
            default_cfg = self.root / "onboard" / "config" / "onboard_example.json"

        self.advanced_drawer = QWidget()
        self.advanced_drawer.setObjectName("onboardAdvanced")
        self.advanced_drawer.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        drawer_layout = QGridLayout(self.advanced_drawer)
        drawer_layout.setContentsMargins(10, 8, 10, 8)
        drawer_layout.setHorizontalSpacing(12)
        drawer_layout.setVerticalSpacing(5)
        drawer_layout.setColumnStretch(1, 1)
        for row_index, name in ((0, "配置与目标"), (2, "画面回传"), (3, "算力与优先级")):
            title = QLabel(name)
            title.setProperty("role", "hint")
            drawer_layout.addWidget(title, row_index, 0)

        config_row = QHBoxLayout()
        self.config_edit = QLineEdit(str(default_cfg))
        self.config_edit.setAccessibleName("机载配置 JSON")
        config_row.addWidget(self.config_edit, 1)
        pick_cfg = QPushButton("选择配置")
        pick_cfg.clicked.connect(self.choose_config)
        config_row.addWidget(pick_cfg)
        reload_map = QPushButton("重载地图")
        reload_map.clicked.connect(self.reload_arena)
        config_row.addWidget(reload_map)
        load_image = QPushButton("加载本地图片测试")
        load_image.clicked.connect(self.load_local_image)
        config_row.addWidget(load_image)
        open_log = QPushButton("打开录制日志")
        open_log.clicked.connect(self.load_jsonl_file)
        config_row.addWidget(open_log)
        drawer_layout.addLayout(config_row, 0, 1)

        target_row = QHBoxLayout()
        self.target_combo = QComboBox()
        self.target_combo.setAccessibleName("Nano 开发板")
        self.target_combo.setMinimumContentsLength(12)
        self.target_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        target_row.addWidget(self.target_combo, 1)
        self.scan_btn = QPushButton("🔍 扫描在线 Nano")
        self.scan_btn.clicked.connect(self.scan_nanos)
        target_row.addWidget(self.scan_btn)
        self.use_target_btn = QPushButton("使用所选开发板")
        self.use_target_btn.clicked.connect(self.apply_selected_target)
        target_row.addWidget(self.use_target_btn)
        drawer_layout.addLayout(target_row, 1, 1)

        preview_row = QHBoxLayout()
        self.preview_enable_chk = QCheckBox("实时预览")
        self.preview_enable_chk.toggled.connect(self._on_preview_enabled_changed)
        preview_row.addWidget(self.preview_enable_chk)

        self.preview_profile_combo = QComboBox()
        for profile_key, profile in PREVIEW_PROFILES.items():
            self.preview_profile_combo.addItem(profile["label"], profile_key)
        self.preview_profile_combo.setAccessibleName("视频预览档位")
        self.preview_profile_combo.currentIndexChanged.connect(self._on_preview_profile_changed)
        preview_row.addWidget(self.preview_profile_combo)

        self.preview_port_spin = QSpinBox()
        self.preview_port_spin.setRange(1024, 65535)
        self.preview_port_spin.setValue(DEFAULT_PREVIEW_PORT)
        self.preview_port_spin.setPrefix("端口 ")
        self.preview_port_spin.setAccessibleName("视频预览端口")
        preview_row.addWidget(self.preview_port_spin)

        self.ssh_fallback_chk = QCheckBox("SSH 回退")
        self.ssh_fallback_chk.setToolTip("通过 SSH 接收视频；关闭预览时暂停显示，板端继续编码。")
        self.ssh_fallback_chk.toggled.connect(self._update_preview_status)
        preview_row.addWidget(self.ssh_fallback_chk)

        self.preview_status_label = QLabel(_PREVIEW_TELEMETRY_STATUS)
        self.preview_status_label.setProperty("role", "hint")
        self.preview_status_label.setWordWrap(True)
        preview_row.addWidget(self.preview_status_label, 1)
        drawer_layout.addLayout(preview_row, 2, 1)

        res_row1 = QHBoxLayout()
        res_row1.setSpacing(6)
        self.preset_buttons = {}
        for key in ("armor_only", "armor_priority", "balanced", "apriltag_priority", "apriltag_only"):
            label = "均衡" if key == "balanced" else VISION_PRESET_SPECS[key]["label"]
            btn = QPushButton(label)
            btn.clicked.connect(lambda _checked=False, preset=key: self.apply_resource_preset(preset))
            res_row1.addWidget(btn)
            self.preset_buttons[key] = btn

        res_row1.addSpacing(6)
        self.ratio_label = QLabel()
        self._on_ratio_slider_changed(50)
        res_row1.addWidget(self.ratio_label)
        self.ratio_slider = QSlider(Qt.Orientation.Horizontal)
        self.ratio_slider.setRange(0, 100)
        self.ratio_slider.setValue(50)
        self.ratio_slider.setMinimumWidth(76)
        self.ratio_slider.setAccessibleName("装甲板算力占比")
        self.ratio_slider.valueChanged.connect(self._on_ratio_slider_changed)
        self.ratio_slider.sliderReleased.connect(self.apply_resource_ratio_from_slider)
        res_row1.addWidget(self.ratio_slider, 1)
        drawer_layout.addLayout(res_row1, 3, 1)

        res_row2 = QHBoxLayout()
        res_row2.setSpacing(6)
        self.armor_en_chk = QCheckBox("装甲板")
        self.armor_en_chk.setChecked(True)
        res_row2.addWidget(self.armor_en_chk)

        self.armor_hz_spin = QDoubleSpinBox()
        self.armor_hz_spin.setRange(0.0, 60.0)
        self.armor_hz_spin.setDecimals(1)
        self.armor_hz_spin.setSingleStep(2.0)
        self.armor_hz_spin.setSpecialValueText("不限频")
        self.armor_hz_spin.setSuffix(" Hz")
        self.armor_hz_spin.setValue(10.0)
        self.armor_hz_spin.setAccessibleName("装甲板频率上限")
        res_row2.addWidget(self.armor_hz_spin)

        self.armor_nice_spin = QSpinBox()
        self.armor_nice_spin.setRange(-20, 19)
        self.armor_nice_spin.setPrefix("nice ")
        self.armor_nice_spin.setValue(2)
        self.armor_nice_spin.setAccessibleName("装甲板 nice 值")
        res_row2.addWidget(self.armor_nice_spin)

        res_row2.addSpacing(8)
        self.tag_en_chk = QCheckBox("AprilTag")
        self.tag_en_chk.setChecked(True)
        res_row2.addWidget(self.tag_en_chk)

        self.tag_hz_spin = QDoubleSpinBox()
        self.tag_hz_spin.setRange(0.0, 30.0)
        self.tag_hz_spin.setDecimals(1)
        self.tag_hz_spin.setSingleStep(1.0)
        self.tag_hz_spin.setSpecialValueText("全速")
        self.tag_hz_spin.setSuffix(" Hz")
        self.tag_hz_spin.setValue(6.0)
        self.tag_hz_spin.setAccessibleName("AprilTag 频率上限")
        res_row2.addWidget(self.tag_hz_spin)

        self.tag_nice_spin = QSpinBox()
        self.tag_nice_spin.setRange(-20, 19)
        self.tag_nice_spin.setPrefix("nice ")
        self.tag_nice_spin.setValue(2)
        self.tag_nice_spin.setAccessibleName("AprilTag nice 值")
        res_row2.addWidget(self.tag_nice_spin)

        res_row2.addStretch()
        drawer_layout.addLayout(res_row2, 4, 1)

        res_feedback = QHBoxLayout()
        res_feedback.setSpacing(6)
        self.auto_policy_chk = QCheckBox("解锁时自动切换")
        self.auto_policy_chk.setChecked(True)
        res_feedback.addWidget(self.auto_policy_chk)

        self.apply_custom_btn = QPushButton("应用自定义")
        self.apply_custom_btn.clicked.connect(self.apply_custom_resource)
        res_feedback.addWidget(self.apply_custom_btn)

        self.res_status_label = QLabel("待发配置：均衡双开 (50%)")
        self.res_status_label.setProperty("role", "hint")
        self.res_status_label.setWordWrap(True)
        res_feedback.addWidget(self.res_status_label, 1)
        drawer_layout.addLayout(res_feedback, 5, 1)
        self.advanced_drawer.hide()
        self._advanced_drawer_anim = SmoothDrawer(self.advanced_drawer, max_height=380)
        self.advanced_btn.toggled.connect(self._advanced_drawer_anim.set_open)
        return self.advanced_drawer

    def _make_canvas_splitter(self):
        self.canvas_splitter = QSplitter(Qt.Orientation.Horizontal)
        self.canvas_splitter.setObjectName("onboardSplitter")
        self.canvas_splitter.setHandleWidth(8)
        self.canvas_splitter.setChildrenCollapsible(False)
        self.canvas_splitter.addWidget(self._make_left_pane())
        self.canvas_splitter.addWidget(self._make_vision_pane())
        self.canvas_splitter.setStretchFactor(0, 1)
        self.canvas_splitter.setStretchFactor(1, 1)
        self.canvas_splitter.setSizes([1000, 1000])
        return self.canvas_splitter

    def _make_left_pane(self):
        left_box = QWidget()
        left_layout = QVBoxLayout(left_box)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(4)
        left_header = QHBoxLayout()
        left_header.setSpacing(4)
        view_switch = QWidget()
        view_switch.setObjectName("onboardViewSwitch")
        switch_layout = QHBoxLayout(view_switch)
        switch_layout.setContentsMargins(0, 0, 0, 0)
        switch_layout.setSpacing(2)
        self.left_view_buttons = QButtonGroup(self)
        for index, title in enumerate(("🗺 2D 场地定位", "🧭 飞控姿态")):
            button = QPushButton(title)
            button.setCheckable(True)
            self.left_view_buttons.addButton(button, index)
            switch_layout.addWidget(button)
        left_header.addWidget(view_switch)
        left_header.addStretch()
        self._map_controls = QWidget()
        map_opt = QHBoxLayout(self._map_controls)
        map_opt.setContentsMargins(0, 0, 0, 0)
        map_opt.setSpacing(6)
        self.rays_check = QCheckBox("ToF 落点")
        self.rays_check.setToolTip("叠加 ToF 测距落点")
        self.rays_check.setChecked(True)
        map_opt.addWidget(self.rays_check)
        clear_btn = QPushButton("清空轨迹")
        clear_btn.clicked.connect(self.clear_views)
        map_opt.addWidget(clear_btn)
        left_header.addWidget(self._map_controls)
        left_layout.addLayout(left_header)

        self.left_stack = QStackedWidget()
        map_page = QWidget()
        map_layout = QVBoxLayout(map_page)
        map_layout.setContentsMargins(0, 0, 0, 0)
        map_layout.setSpacing(4)
        self.arena_map = RealArenaMap()
        self.arena_map.setMinimumSize(300, 185)
        self.rays_check.toggled.connect(self._toggle_rays)
        map_layout.addWidget(self.arena_map, 1)

        self.loc_tiles = {
            "enu": StatTile("位置 ENU", "m"),
            "vel_yaw": StatTile("航向 / 速度", ""),
            "validity": StatTile("定位有效性", ""),
            "fc": StatTile("飞控状态", ""),
            "tof": StatTile("ToF 有效点", ""),
            "sync_bias": StatTile("对时 / IMU 零偏", ""),
        }
        map_layout.addWidget(self._make_metrics_strip(self.loc_tiles))
        self.left_stack.addWidget(map_page)

        self.attitude_host = QWidget()
        attitude_layout = QVBoxLayout(self.attitude_host)
        attitude_layout.setContentsMargins(0, 0, 0, 0)
        attitude_placeholder = QLabel("飞控姿态随监控接入")
        attitude_placeholder.setAlignment(Qt.AlignmentFlag.AlignCenter)
        attitude_placeholder.setProperty("role", "hint")
        attitude_layout.addWidget(attitude_placeholder)
        self.left_stack.addWidget(self.attitude_host)
        self.left_view_buttons.idClicked.connect(self.select_left_view)
        self.select_left_view(0)
        left_layout.addWidget(self.left_stack, 1)
        return left_box

    def _make_vision_pane(self):
        right_box = QWidget()
        right_layout = QVBoxLayout(right_box)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(4)
        header = QHBoxLayout()
        title = QLabel("视觉观测")
        title.setProperty("role", "sectionTitle")
        title.setMinimumHeight(26)
        title.setToolTip("绿框：装甲板主目标。青色或紫色框：AprilTag。黄边：顶边 T3→T2。")
        header.addWidget(title)
        header.addStretch()
        self.status_dot = PulseDot("muted", False)
        header.addWidget(self.status_dot, 0, Qt.AlignmentFlag.AlignVCenter)
        self.status_hint = QLabel("待启动")
        self.status_hint.setObjectName("onboardVisionStatus")
        header.addWidget(self.status_hint)
        right_layout.addLayout(header)

        self.vision_canvas = ArmorVisionCanvas()
        self.vision_canvas.setMinimumSize(300, 185)
        right_layout.addWidget(self.vision_canvas, 1)
        self.vis_tiles = {
            "target": StatTile("装甲板目标", ""),
            "apriltag": StatTile("AprilTag 状态", ""),
            "apriltag_pose": StatTile("Tag 航向 / 重力误差", ""),
            "timing": StatTile("NPU + PnP 耗时", "ms"),
            "frames": StatTile("累计处理", "帧"),
            "score_err": StatTile("置信度 / 重投影误差", ""),
            "cam_rdf": StatTile("相机 RDF（右/下/前）", "m"),
            "body_flu": StatTile("机体 FLU（前/左/上）", "m"),
        }
        right_layout.addWidget(self._make_metrics_strip(self.vis_tiles))
        return right_box

    @staticmethod
    def _make_metrics_strip(tiles):
        strip = QScrollArea()
        strip.setObjectName("onboardMetrics")
        strip.setWidgetResizable(True)
        strip.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        strip.setFixedHeight(52)
        row = QWidget()
        layout = QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        for tile in tiles.values():
            tile.layout().setContentsMargins(8, 4, 8, 4)
            layout.addWidget(tile, 1)
        strip.setWidget(row)
        return strip

    def _make_replay_host(self):
        self.replay_host = QWidget()
        self.replay_host.setObjectName("onboardReplay")
        self.replay_host.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        replay_layout = QHBoxLayout(self.replay_host)
        replay_layout.setContentsMargins(8, 4, 8, 4)
        self._open_replay_btn = QPushButton("打开录制日志")
        self._open_replay_btn.clicked.connect(self.load_jsonl_file)
        replay_layout.addWidget(self._open_replay_btn, 0, Qt.AlignmentFlag.AlignLeft)
        self.replay_host.hide()
        self._replay_drawer_anim = SmoothDrawer(self.replay_host, max_height=280)
        return self.replay_host

    def _make_log_bar(self):
        log_bar = QHBoxLayout()
        log_bar.setSpacing(8)
        self.log_toggle_btn = QPushButton("📋 运行日志")
        self.log_toggle_btn.setCheckable(True)
        log_bar.addWidget(self.log_toggle_btn)
        self.log_preview = QLabel("暂无运行日志")
        self.log_preview.setObjectName("onboardLogPreview")
        self.log_preview.setTextFormat(Qt.TextFormat.PlainText)
        self.log_preview.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        log_bar.addWidget(self.log_preview, 1)

        self.log_drawer = QWidget()
        self.log_drawer.setObjectName("onboardLogDrawer")
        log_layout = QVBoxLayout(self.log_drawer)
        log_layout.setContentsMargins(0, 0, 0, 0)
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMinimumHeight(64)
        self.log_box.setMaximumHeight(160)
        self.log_box.document().setMaximumBlockCount(500)
        log_layout.addWidget(self.log_box)
        self.log_drawer.hide()
        self._log_drawer_anim = SmoothDrawer(self.log_drawer, max_height=168)
        self.log_toggle_btn.toggled.connect(self._log_drawer_anim.set_open)
        return log_bar

    def set_theme(self, dark):
        self.apply_theme(dark)

    def apply_theme(self, dark: bool):
        self.dark = bool(dark)
        colors = theme.tokens(self.dark)
        self.setStyleSheet(theme.stylesheet(self.dark) + f"""
            QWidget#onboardAdvanced, QWidget#onboardReplay {{
                background: {colors['surface']};
                border: 1px solid {colors['border']};
                border-radius: 8px;
            }}
            QWidget#onboardAdvanced QLabel, QWidget#onboardAdvanced QCheckBox {{
                background: transparent;
            }}
            QPushButton, QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {{
                padding: 3px 8px;
                min-height: 18px;
            }}
            QComboBox, QSpinBox, QDoubleSpinBox {{
                padding-right: 22px;
            }}
            QPushButton:focus {{
                border-color: {colors['accent']};
            }}
            QPushButton:checked {{
                background: {colors['accent_soft']};
                color: {colors['accent']};
                border: 1px solid {colors['accent_border']};
            }}
            QWidget#onboardViewSwitch QPushButton {{
                padding-left: 6px;
                padding-right: 6px;
            }}
            QWidget#onboardViewSwitch QPushButton:checked {{
                border-color: {colors['accent']};
                font-weight: 600;
            }}
            QSplitter#onboardSplitter::handle {{
                background: {colors['border']};
                border: 2px solid {colors['bg']};
                border-radius: 4px;
            }}
            QSplitter#onboardSplitter::handle:hover {{
                background: {colors['accent']};
            }}
            QLabel#onboardTarget, QLabel#onboardVisionStatus {{
                color: {colors['ink_soft']};
                background: {colors['surface_alt']};
                border: 1px solid {colors['border']};
                border-radius: 9px;
                padding: 3px 8px;
                font-size: 12px;
            }}
            QLabel#onboardVisionStatus[tone="accent"] {{
                color: {colors['accent']};
                background: {colors['accent_soft']};
                border-color: {colors['accent_border']};
                font-weight: 600;
            }}
            QLabel#onboardVisionStatus[tone="ok"] {{
                color: {colors['ok']};
                background: {colors['ok_soft']};
                border-color: {colors['ok']};
                font-weight: 600;
            }}
            QLabel#onboardVisionStatus[tone="warn"] {{
                color: {colors['warn']};
                background: {colors['warn_soft']};
                border-color: {colors['warn']};
                font-weight: 600;
            }}
            QLabel#onboardLogPreview, QWidget#onboardAdvanced QLabel[role="hint"] {{
                color: {colors['ink_soft']};
                font-size: 12px;
            }}
            QScrollArea#onboardMetrics {{
                border: none;
                background: transparent;
            }}
            QScrollArea#onboardMetrics QWidget#statTile {{
                background: {colors['surface_alt']};
                border: 1px solid {colors['border']};
                border-radius: 6px;
            }}
            QScrollArea#onboardMetrics QLabel[role="metric"] {{
                font-size: 13px;
                font-weight: 600;
            }}
            QScrollArea#onboardMetrics QLabel[role="hint"],
            QScrollArea#onboardMetrics QLabel[role="metricUnit"] {{
                color: {colors['ink_soft']};
                font-size: 11px;
            }}
            QWidget#onboardLogDrawer QPlainTextEdit {{
                background: {colors['surface_sunken']};
                color: {colors['ink']};
                border: 1px solid {colors['border']};
                border-radius: 6px;
            }}
        """)
        self.arena_map.set_theme(self.dark)
        self.vision_canvas.set_theme(self.dark)
        if hasattr(self, "status_dot"):
            self.status_dot.set_theme(self.dark)

    def _set_vision_status(self, text: str, tone: str = "muted", pulsing: bool = False, tooltip=None) -> None:
        self.status_hint.setText(text)
        if tooltip is not None:
            self.status_hint.setToolTip(tooltip)
        prop_tone = "" if tone == "muted" else tone
        if self.status_hint.property("tone") != prop_tone:
            self.status_hint.setProperty("tone", prop_tone)
            self.status_hint.style().unpolish(self.status_hint)
            self.status_hint.style().polish(self.status_hint)
        if hasattr(self, "status_dot"):
            self.status_dot.set_state(tone, pulsing)

    def select_left_view(self, index: int) -> None:
        button = self.left_view_buttons.button(index)
        if button is not None:
            previous = self.left_stack.currentIndex()
            button.setChecked(True)
            self.left_stack.setCurrentIndex(index)
            self._map_controls.setVisible(index == 0)
            if index != previous:
                fade_in_widget(self.left_stack.currentWidget(), duration_ms=135, start_opacity=0.86)

    def set_attitude_widget(self, widget: QWidget) -> None:
        self._mount_content(self.attitude_host, widget)

    def set_replay_bar_widget(self, widget: QWidget) -> None:
        self._mount_content(self.replay_host, widget)

    @staticmethod
    def _mount_content(host, widget):
        layout = host.layout()
        previous = layout.itemAt(0).widget()
        if previous is widget:
            return
        previous.hide()
        layout.removeWidget(previous)
        previous.setParent(None)
        layout.addWidget(widget)
        widget.show()

    def show_replay_bar(self, visible: bool) -> None:
        if hasattr(self, "_replay_drawer_anim"):
            self._replay_drawer_anim.set_open(visible)
        else:
            self.replay_host.setVisible(visible)

    def _on_mode_changed(self, _index):
        self.show_replay_bar(self.mode_combo.currentData() == "replay")

    def _start_selected_mode(self):
        mode = self.mode_combo.currentData()
        if mode == "replay":
            self.show_replay_bar(True)
            if self.replay_host.layout().itemAt(0).widget() is self._open_replay_btn:
                self.load_jsonl_file()
        elif mode == "vision_live":
            self.start_vision_live()
        else:
            self.start_stream()

    def _toggle_rays(self, checked):
        self.arena_map.show_rays = bool(checked)
        self.arena_map.update()

    def log(self, text):
        stamp = datetime.now().strftime("%H:%M:%S")
        self.log_box.appendPlainText(f"[{stamp}] {text}")
        lines = str(text).strip().splitlines()
        if lines:
            self.log_preview.setText(f"[{stamp}] {lines[-1]}")
            self.log_preview.setToolTip(str(text))

    def choose_config(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择机载配置 JSON",
            str(self.root / "onboard" / "config"),
            "JSON (*.json)",
        )
        if path:
            self.config_edit.setText(path)
            self.reload_arena()

    def reload_arena(self, silent=False):
        cfg_text = self.config_edit.text().strip()
        if not cfg_text:
            return
        try:
            geo = load_arena_geometry(cfg_text)
            self.arena_map.set_arena(geo)
            if not silent:
                self.log(
                    f"已加载场地配置：{Path(cfg_text).name} · 墙段 {len(geo['walls'])} 条 · "
                    f"ToF 外参 {len(geo['mounts'])} 颗"
                )
        except Exception as exc:
            if not silent:
                self.log(f"配置解析失败：{exc}")

    def clear_views(self):
        self.arena_map.reset_state()
        self.vision_canvas.reset_state()
        for tile in (*self.loc_tiles.values(), *self.vis_tiles.values()):
            tile.set_value(None)

    def _on_ratio_slider_changed(self, value):
        percent = int(value)
        self.ratio_label.setText(f"装甲板 {percent}%")
        self.ratio_label.setToolTip(f"AprilTag {100 - percent}% · 装甲板 {percent}%")

    def _sync_controls_from_spec(self, spec_dict, *, auto_policy=None):
        blockers = [
            QSignalBlocker(self.ratio_slider),
            QSignalBlocker(self.armor_en_chk),
            QSignalBlocker(self.armor_hz_spin),
            QSignalBlocker(self.armor_nice_spin),
            QSignalBlocker(self.tag_en_chk),
            QSignalBlocker(self.tag_hz_spin),
            QSignalBlocker(self.tag_nice_spin),
            QSignalBlocker(self.auto_policy_chk),
        ]
        _ = blockers
        if "armor_share_pct" in spec_dict:
            pct = int(round(float(spec_dict["armor_share_pct"])))
            self.ratio_slider.setValue(pct)
            self._on_ratio_slider_changed(pct)
        if "armor_enabled" in spec_dict:
            self.armor_en_chk.setChecked(bool(spec_dict["armor_enabled"]))
        if "armor_max_hz" in spec_dict:
            self.armor_hz_spin.setValue(float(spec_dict["armor_max_hz"]))
        if "armor_nice" in spec_dict:
            self.armor_nice_spin.setValue(int(spec_dict["armor_nice"]))
        if "apriltag_enabled" in spec_dict:
            self.tag_en_chk.setChecked(bool(spec_dict["apriltag_enabled"]))
        if "apriltag_max_hz" in spec_dict:
            self.tag_hz_spin.setValue(float(spec_dict["apriltag_max_hz"]))
        if "apriltag_nice" in spec_dict:
            self.tag_nice_spin.setValue(int(spec_dict["apriltag_nice"]))
        if auto_policy is not None:
            self.auto_policy_chk.setChecked(bool(auto_policy))

    def _dispatch_resource_command(self, payload, desc):
        self._selected_resource_cmd = dict(payload)
        if self.worker is not None:
            self.worker.send_command(payload)
            self.res_status_label.setText(f"已下发热指令：{desc}…")
            self.log(f"已发送算力热调指令：{desc}")
        else:
            self.res_status_label.setText(f"待发配置：{desc}")

    def apply_resource_preset(self, preset_key):
        spec = VISION_PRESET_SPECS[preset_key]
        self._sync_controls_from_spec(spec, auto_policy=False)
        cmd = build_vision_resource_command(
            preset=preset_key,
            auto_flight_policy=False,
            source="host_gui_preset",
        )
        self._dispatch_resource_command(cmd, f"{spec['label']} ({spec['armor_share_pct']:.0f}%)")

    def apply_resource_ratio_from_slider(self):
        pct = float(self.ratio_slider.value())
        self.auto_policy_chk.setChecked(False)
        cmd = build_vision_resource_command(
            armor_share_pct=pct,
            auto_flight_policy=False,
            source="host_gui_slider",
        )
        self._dispatch_resource_command(cmd, f"比例 {pct:.0f}% 装甲板")

    def apply_custom_resource(self):
        cmd = build_vision_resource_command(
            preset="custom",
            armor_share_pct=float(self.ratio_slider.value()),
            armor_enabled=self.armor_en_chk.isChecked(),
            armor_max_hz=self.armor_hz_spin.value(),
            armor_nice=self.armor_nice_spin.value(),
            apriltag_enabled=self.tag_en_chk.isChecked(),
            apriltag_max_hz=self.tag_hz_spin.value(),
            apriltag_nice=self.tag_nice_spin.value(),
            auto_flight_policy=self.auto_policy_chk.isChecked(),
            source="host_gui_custom",
        )
        desc = (
            f"自定义(Armor={'开' if cmd['armor_enabled'] else '关'} {cmd['armor_max_hz']:.1f}Hz, "
            f"Tag={'开' if cmd['apriltag_enabled'] else '关'} {cmd['apriltag_max_hz']:.1f}Hz)"
        )
        self._dispatch_resource_command(cmd, desc)

    def _get_ssh_credentials(self):
        if self.local_ssh_override is not None:
            return dict(self.local_ssh_override), ""
        if self.credentials_provider is not None:
            return self.credentials_provider()
        cfg_file = self.root / "config" / "local.json"
        if cfg_file.exists():
            ssh = json.loads(cfg_file.read_text(encoding="utf-8")).get("ssh", {})
            return ssh, ""
        return {"host": "", "port": 22, "user": "root"}, ""

    def _seed_paired_targets(self):
        boards = load_paired_boards(self.root)
        self.target_combo.clear()
        if not boards:
            self.target_combo.addItem("点击“扫描在线 Nano”自动发现局域网开发板", None)
            self.use_target_btn.setEnabled(False)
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
            self.target_combo.addItem(entry["display_label"], entry)
        self.use_target_btn.setEnabled(self.target_combo.count() > 0 and self.target_combo.itemData(0) is not None)

    def set_discovered_boards(self, boards):
        self.target_combo.clear()
        if not boards:
            self.target_combo.addItem("未发现在线 Nano（请确认开发板已上电联网）", None)
            self.use_target_btn.setEnabled(False)
            return
        for item in boards:
            label = item.get("display_label") or format_discovered_board_label(item)
            self.target_combo.addItem(label, item)
        self.use_target_btn.setEnabled(True)

    def refresh_target_summary(self):
        ssh_settings, _ = self._get_ssh_credentials()
        host = str(ssh_settings.get("host") or "").strip()
        port = int(ssh_settings.get("port") or 22)
        user = str(ssh_settings.get("user") or "root").strip() or "root"
        if not host:
            summary = "未选择 Nano"
        else:
            summary = f"{user}@{host}:{port}"
            matched = find_paired_board(self.root, ip=host)
            if matched:
                vehicle_id = matched.get("vehicle_id")
                vehicle = f"#{vehicle_id} " if vehicle_id is not None else ""
                summary += f" · {vehicle}Ed25519 免密"
        self.target_badge.setText(summary)
        self.target_badge.setToolTip(summary)

    def scan_nanos(self):
        if self.scan_requester is not None:
            self.scan_requester()
            return
        if self.discovery_worker is not None:
            return
        ssh_settings, _ = self._get_ssh_credentials()
        extra = [ssh_settings.get("host", "")] if ssh_settings.get("host") else []
        self.scan_btn.setEnabled(False)
        self.scan_btn.setText("扫描中…")
        worker = NanoDiscoveryWorker(self.root, timeout_s=1.2, extra_hosts=extra)
        self.discovery_worker = worker

        def _on_done(boards):
            self.set_discovered_boards(boards)
            if boards:
                self.log(f"局域网扫描发现 {len(boards)} 个可达 Nano 端点；首选：{boards[0]['display_label']}")
                cur_ssh, _ = self._get_ssh_credentials()
                if not str(cur_ssh.get("host") or "").strip():
                    self.apply_selected_target()
            else:
                self.log("局域网扫描未发现在线 Nano，请检查供电、热点/路由器连接。")

        def _on_finished():
            self.scan_btn.setEnabled(True)
            self.scan_btn.setText("🔍 扫描在线 Nano")
            if self.discovery_worker is worker:
                self.discovery_worker = None
            worker.deleteLater()

        worker.discovered.connect(_on_done)
        worker.failure.connect(self.log)
        worker.finished.connect(_on_finished)
        worker.start()

    def apply_selected_target(self):
        item = self.target_combo.currentData()
        if not isinstance(item, dict) or not item.get("ip"):
            return
        if callable(self.target_setter):
            self.local_ssh_override = None
            self.target_setter(item)
        else:
            self.local_ssh_override = {
                "host": item["ip"],
                "port": int(item.get("ssh_port") or 22),
                "user": str(item.get("ssh_user") or "root"),
            }
        self.refresh_target_summary()
        self.log(f"已切换真机连接目标：{item.get('display_label') or item['ip']}")

    def _on_preview_profile_changed(self, _index):
        profile = PREVIEW_PROFILES[self.preview_profile_combo.currentData()]
        self.preview_enable_chk.setChecked(profile["enabled"])

    def _on_preview_enabled_changed(self, enabled):
        if enabled and self.preview_profile_combo.currentData() == "off":
            with QSignalBlocker(self.preview_profile_combo):
                self.preview_profile_combo.setCurrentIndex(self.preview_profile_combo.findData("eco"))
        if self.worker is not None and self.worker.action in ("stream", "vision_live"):
            self.worker.set_preview_enabled(enabled)
            if not enabled:
                self.vision_canvas.set_preview_paused("纯遥测")
        self._update_preview_status()

    def _update_preview_status(self):
        live_worker = self.worker if self.worker is not None and self.worker.action in ("stream", "vision_live") else None
        if self.preview_enable_chk.isChecked():
            ssh_mode = live_worker.ssh_fallback if live_worker else self.ssh_fallback_chk.isChecked()
            mode = "SSH回退" if ssh_mode else "TCP直连"
            status = f"当前：等待画面 · {mode}" if live_worker else f"待启动：{mode}"
        elif live_worker and live_worker.ssh_fallback:
            status = "当前：SSH回退 · 已暂停显示"
        else:
            status = _PREVIEW_TELEMETRY_STATUS
        self.preview_status_label.setText(status)

    def _launch_worker(self, action):
        if self.worker is not None:
            self.log("已有真机任务正在运行，请先停止或等待完成。")
            return
        ssh_settings, password = self._get_ssh_credentials()
        if not ssh_settings.get("host", "").strip():
            self.log("请在“参数与算力”中扫描并选择 Nano，或填写开发板 IP 地址。")
            return
        cfg_path = Path(self.config_edit.text().strip())
        if not cfg_path.is_file():
            self.log(f"机载配置文件不存在：{cfg_path}")
            return
        self.reload_arena(silent=True)
        worker = OnboardWorker(
            self.root,
            ssh_settings,
            password,
            action,
            cfg_path,
            initial_vision_resource=self._selected_resource_cmd,
            preview_profile=self.preview_profile_combo.currentData(),
            preview_enabled=self.preview_enable_chk.isChecked(),
            preview_port=self.preview_port_spin.value(),
            ssh_fallback=self.ssh_fallback_chk.isChecked(),
        )
        self.worker = worker
        worker.host_key.connect(
            lambda host, key, w=worker: w.answer_key(
                QMessageBox.question(
                    self,
                    "首次连接 Nano",
                    f"主机：{host}\n密钥指纹：{key}\n是否信任并保存此密钥？",
                )
                == QMessageBox.StandardButton.Yes
            )
        )
        worker.message.connect(self.log)
        worker.failure.connect(self.log)
        worker.record.connect(self.consume_record)
        worker.snapshot_ready.connect(self._on_snapshot_ready)
        worker.preview_stats.connect(self._on_preview_stats)
        worker.finished.connect(lambda w=worker: self._worker_finished(w))
        if action in ("stream", "vision_live"):
            self.preview_profile_combo.setEnabled(False)
            self.preview_port_spin.setEnabled(False)
            self.ssh_fallback_chk.setEnabled(False)
            if not self.preview_enable_chk.isChecked():
                self.vision_canvas.set_preview_paused()
            self._update_preview_status()
        mode_desc = {
            "stream": "全栈主控",
            "vision_live": "实时视觉",
            "vision_snapshot": "单帧抓拍",
        }.get(action, action)
        self._set_vision_status(
            "连接中",
            tone="accent",
            pulsing=True,
            tooltip=f"{mode_desc} · {ssh_settings['host'].strip()}",
        )
        worker.start()

    def start_stream(self):
        self.arena_map.reset_state()
        self._launch_worker("stream")

    def start_vision_live(self):
        self.vision_canvas.reset_state()
        self._launch_worker("vision_live")

    def capture_vision_snapshot(self):
        if self.worker is not None and self.worker.action in ("stream", "vision_live"):
            if self.worker.ssh_fallback:
                self.log("SSH回退模式下，请先停止实时任务再抓拍。")
            else:
                self.worker.request_live_grab_once()
            return
        self._launch_worker("vision_snapshot")

    def stop_worker(self):
        if self.worker is not None:
            self.worker.stop()
            self._set_vision_status("停止中", tone="warn", pulsing=True)
            self.log("正在向板端发送停机信号…")

    def _worker_finished(self, worker):
        if self.worker is worker:
            self.worker = None
            self.preview_profile_combo.setEnabled(True)
            self.preview_port_spin.setEnabled(True)
            self.ssh_fallback_chk.setEnabled(True)
            self._update_preview_status()
            self._set_vision_status("待启动", tone="muted", pulsing=False, tooltip="")
        worker.deleteLater()

    def _on_snapshot_ready(self, image, record):
        if record:
            self.vision_canvas.set_apriltag(None, track_rate=False)
            self.vision_canvas.set_vision(record, track_rate=False)
        self.vision_canvas.set_image(image, single_shot=True, stream_kbps=0.0)

    def _on_live_frame_ready(self, image, board_cam_fps):
        self.vision_canvas.set_image(image, board_cam_fps=board_cam_fps, single_shot=False)

    def _on_preview_stats(self, image, board_cam_fps, stream_kbps, transport_mode):
        if not self.preview_enable_chk.isChecked():
            if image.isNull() and not self.vision_canvas.is_single_snapshot:
                self.vision_canvas.set_preview_paused()
            return
        if image.isNull():
            if transport_mode != "纯遥测":
                self.vision_canvas.set_preview_paused(transport_mode)
                self._update_preview_status()
            return
        self.vision_canvas.set_image(
            image, board_cam_fps=board_cam_fps, stream_kbps=stream_kbps, transport_mode=transport_mode,
        )
        self.preview_status_label.setText(f"当前：{transport_mode} · {stream_kbps:.1f} KB/s")

    def toggle_recording(self):
        if self.recording_handle is not None:
            self._close_recording()
            return
        logs_dir = self.root / "logs"
        logs_dir.mkdir(parents=True, exist_ok=True)
        path = logs_dir / f"ONBOARD_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
        self.recording_handle = path.open("w", encoding="utf-8")
        self.recording_path = path
        self.recorded_count = 0
        self.record_btn.setText("■ 停止录制")
        self.record_btn.setProperty("variant", "danger")
        self.record_btn.style().unpolish(self.record_btn)
        self.record_btn.style().polish(self.record_btn)
        self.log(f"开始录制真机日志：{path.name}")

    def _close_recording(self):
        if self.recording_handle is not None:
            handle = self.recording_handle
            path = self.recording_path
            count = self.recorded_count
            self.recording_handle = None
            self.recording_path = None
            handle.close()
            self.log(f"已保存真机日志：{path.name}（共 {count} 条）")
        self.record_btn.setText("● 录制")
        self.record_btn.setProperty("variant", "")
        self.record_btn.style().unpolish(self.record_btn)
        self.record_btn.style().polish(self.record_btn)

    def consume_record(self, record):
        """处理单条 localization / tof_frame / vision 记录并刷新左右两侧面板。"""
        if self.recording_handle is not None:
            try:
                self.recording_handle.write(json.dumps(record, ensure_ascii=False) + "\n")
                self.recording_handle.flush()
                self.recorded_count += 1
            except OSError:
                self._close_recording()

        rtype = record.get("type")
        if self.worker is not None and self.status_hint.text() == "连接中":
            self._set_vision_status("运行中", tone="ok", pulsing=True)
        if rtype == "localization":
            self.arena_map.update_localization(record)
            pos = record.get("position_m", [0.0, 0.0, 0.0])
            vel = record.get("velocity_mps", [0.0, 0.0, 0.0])
            yaw_deg = math.degrees(float(record.get("yaw_rad", 0.0) or 0.0))
            speed = math.sqrt(sum(float(v) ** 2 for v in vel)) if len(vel) == 3 else 0.0
            self.loc_tiles["enu"].set_value(f"{pos[0]:+.2f}, {pos[1]:+.2f}, {pos[2]:+.2f}")
            self.loc_tiles["vel_yaw"].set_value(f"{yaw_deg:+.1f}° · {speed:.2f} m/s")
            ts = bool(record.get("time_sync"))
            bias = bool(record.get("imu_bias_ready"))
            self.loc_tiles["sync_bias"].set_value(
                f"{'已同步' if ts else '等待对时'} / {'已就绪' if bias else '标定中'}",
                tone="ok" if (ts and bias) else "warn",
            )
            xy_ok = bool(record.get("xy_valid"))
            z_ok = bool(record.get("z_valid"))
            self.loc_tiles["validity"].set_value(
                f"XY:{'有效' if xy_ok else '无效'} · Z:{'有效' if z_ok else '无效'}",
                tone="ok" if (xy_ok and z_ok) else ("warn" if z_ok else "danger"),
            )
            armed = bool(record.get("armed"))
            offb = bool(record.get("offboard"))
            self.loc_tiles["fc"].set_value(
                f"{'已解锁' if armed else '未解锁'}" + (" · Offboard" if offb else ""),
                tone="ok" if armed else "",
            )
            if "vision_completed" in record:
                self.vis_tiles["frames"].set_value(str(record["vision_completed"]))
        elif rtype == "tof_frame":
            self.arena_map.update_tof(record)
            parts = []
            for sidx, frec in sorted(self.arena_map.tof_frames.items()):
                valid = frec.get("valid", [])
                n_ok = sum(1 for value in valid if value)
                parts.append(f"#{sidx}:{n_ok}/{len(valid)}")
            self.loc_tiles["tof"].set_value(" · ".join(parts) if parts else None)
        elif rtype == "vision":
            self.vision_canvas.set_vision(record)
            det_n = int(record.get("detections", 0))
            if record.get("pnp_valid"):
                cid = int(record.get("color_id", -1))
                cname, _ = ARMOR_COLOR_NAMES.get(cid, ("未知", ""))
                cls_id = int(record.get("class_id", -1))
                cls_name = (
                    ARMOR_CLASS_NAMES[cls_id]
                    if 0 <= cls_id < len(ARMOR_CLASS_NAMES)
                    else f"类别{cls_id}"
                )
                self.vis_tiles["target"].set_value(f"{det_n} 个 · {cname}{cls_name}", tone="ok")
                self.vis_tiles["score_err"].set_value(
                    f"{float(record.get('score', 0.0)):.2f} / {float(record.get('reprojection_error_px', 0.0)):.2f} px",
                    tone="ok" if float(record.get("reprojection_error_px", 99.0)) <= 3.0 else "warn",
                )
                cam = record.get("camera_rdf_m", [0.0, 0.0, 0.0])
                body = record.get("body_flu_m", [0.0, 0.0, 0.0])
                self.vis_tiles["cam_rdf"].set_value(f"{cam[0]:+.2f}, {cam[1]:+.2f}, {cam[2]:+.2f}")
                self.vis_tiles["body_flu"].set_value(f"{body[0]:+.2f}, {body[1]:+.2f}, {body[2]:+.2f}")
            else:
                self.vis_tiles["target"].set_value(f"检出 {det_n} 个 · 无有效 PnP", tone="warn" if det_n else "")
                self.vis_tiles["score_err"].set_value(None)
                self.vis_tiles["cam_rdf"].set_value(None)
                self.vis_tiles["body_flu"].set_value(None)
            c_ms = float(record.get("compute_ms", -1.0))
            p_ms = float(record.get("pnp_ms", -1.0))
            if c_ms >= 0:
                self.vis_tiles["timing"].set_value(
                    f"{c_ms:.1f}" + (f" + {p_ms:.1f}" if p_ms >= 0 else "")
                )
        elif rtype == "apriltag":
            live_task = self.worker is not None and self.worker.action in ("stream", "vision_live")
            self.vision_canvas.set_apriltag(record, track_rate=live_task or not self.vision_canvas.is_single_snapshot)
            tid = int(record.get("tag_id", -1))
            det_n = int(record.get("detections", 0))
            cal_mode = str(record.get("calibration_mode", "none"))
            mode_txt = APRILTAG_MODE_LABELS.get(cal_mode, cal_mode)
            t_ms = float(record.get("compute_ms", -1.0))
            if tid >= 0:
                accepted = bool(record.get("accepted"))
                tone = "ok" if accepted else ("warn" if cal_mode == "bench_observe" else "danger")
                self.vis_tiles["apriltag"].set_value(f"ID #{tid} · {mode_txt}", tone=tone)
                if "yaw_obs_deg" in record:
                    yaw_d = float(record.get("yaw_obs_deg", 0.0))
                    rp_err = float(record.get("imu_rp_err_deg", 0.0))
                    self.vis_tiles["apriltag_pose"].set_value(
                        f"{yaw_d:+.1f}° / RP {rp_err:.1f}° ({t_ms:.1f}ms)",
                        tone="ok" if rp_err <= 15.0 else "danger",
                    )
                else:
                    rej = record.get("reject_reason", "无位姿")
                    self.vis_tiles["apriltag_pose"].set_value(f"{rej} ({t_ms:.1f}ms)", tone="warn")
            else:
                self.vis_tiles["apriltag"].set_value(f"检出 {det_n} 个 · 待机 ({t_ms:.1f}ms)")
                self.vis_tiles["apriltag_pose"].set_value(None)
        elif rtype == "vision_resource":
            self.vision_canvas.set_resource_status(record)
            self._sync_controls_from_spec(record, auto_policy=record.get("auto_flight_policy"))
            p_key = str(record.get("preset", "custom"))
            p_name = VISION_PRESET_SPECS.get(p_key, {}).get("label", p_key)
            pct = float(record.get("armor_share_pct", 0.0))
            rev = int(record.get("revision", 0))
            a_str = (
                f"{record.get('armor_max_hz', 0.0):.0f}Hz"
                if record.get("armor_max_hz", 0.0) > 0
                else "全速"
            ) if record.get("armor_enabled") else "关"
            t_str = (
                f"{record.get('apriltag_max_hz', 0.0):.0f}Hz"
                if record.get("apriltag_max_hz", 0.0) > 0
                else "全速"
            ) if record.get("apriltag_enabled") else "关"
            self.res_status_label.setText(
                f"板端生效：{p_name} ({pct:.0f}%) · Armor:{a_str} / Tag:{t_str} · rev#{rev}"
            )

    def load_jsonl_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "打开真机 onboard JSONL 日志",
            str(self.root / "logs"),
            "JSONL (*.jsonl);;All Files (*)",
        )
        if not path:
            return
        self.clear_views()
        self.reload_arena(silent=True)
        count = 0
        try:
            for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
                if not line.strip():
                    continue
                rec = json.loads(line)
                if isinstance(rec, dict) and rec.get("type") in ("localization", "tof_frame", "vision", "apriltag", "vision_resource"):
                    self.consume_record(rec)
                    count += 1
            self.log(f"已回放真机日志 {Path(path).name}：共载入 {count} 条记录。")
        except Exception as exc:
            self.log(f"日志读取失败：{exc}")

    def load_local_image(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "打开相机 PPM/PNG 图像",
            str(self.root),
            "Images (*.ppm *.png *.jpg *.jpeg *.bmp)",
        )
        if not path:
            return
        img = QImage(path)
        if img.isNull():
            self.log(f"无法解码图像：{path}")
            return
        self.vision_canvas.set_image(img, single_shot=True)
        self.log(f"已载入图像：{Path(path).name} ({img.width()}×{img.height()})")

    def is_busy(self) -> bool:
        return self.worker is not None or self.discovery_worker is not None

    def shutdown(self):
        for item in (
            getattr(self, "status_dot", None),
            getattr(self, "_advanced_drawer_anim", None),
            getattr(self, "_log_drawer_anim", None),
            getattr(self, "_replay_drawer_anim", None),
        ):
            if item is not None:
                item.stop()
        self._close_recording()
        if self.worker is not None:
            self.worker.stop()
        if self.discovery_worker is not None:
            self.discovery_worker.stop()
        return not self.is_busy()
