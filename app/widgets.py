"""@file widgets.py
@brief 指标卡片与飞控姿态自绘控件。
接收端更新缓存并调用 update，Qt 随后触发 paintEvent；绘制只读取当前缓存，尺寸变化时重新计算像素坐标。
"""

import math
import time

from PySide6.QtCore import QEasingCurve, QPointF, QRectF, Qt, QTimer, QVariantAnimation
from PySide6.QtGui import (
    QColor,
    QFont,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QPolygonF,
    QRadialGradient,
)
from PySide6.QtWidgets import QHBoxLayout, QLabel, QVBoxLayout, QWidget

from . import theme
from .ui_motion import is_motion_enabled

FONT_TINY = 9


class StatTile(QWidget):
    """@brief 单个关键指标的卡片：标题、数值、单位与可选说明。
    @note 数值为空时显示占位符而不是 0，避免把「没有数据」误读成「测量值为零」。
    """

    def __init__(self, title, unit="", placeholder="—"):
        """@param title 指标名称，显示在数值上方。
        @param unit 单位，显示在数值右侧，可为空。
        @param placeholder 无数值时显示的占位文本。
        """
        super().__init__()
        self.setObjectName("statTile")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self._placeholder = placeholder
        self._hovered = False
        self._pulse = 0.0
        self._last_pulse_t = 0.0
        self._pulse_anim = QVariantAnimation(self)
        self._pulse_anim.setDuration(280)
        self._pulse_anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        self._pulse_anim.valueChanged.connect(self._on_pulse_step)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 9, 12, 9)
        layout.setSpacing(1)
        self.title = QLabel(title)
        self.title.setProperty("role", "hint")
        row = QHBoxLayout()
        row.setSpacing(4)
        self.value = QLabel(placeholder)
        self.value.setProperty("role", "metric")
        self.unit = QLabel(unit)
        self.unit.setProperty("role", "metricUnit")
        row.addWidget(self.value)
        row.addWidget(self.unit, 0, Qt.AlignmentFlag.AlignBottom)
        row.addStretch()
        layout.addWidget(self.title)
        layout.addLayout(row)
        self._tone = ""
        self._last_text = placeholder

    def _on_pulse_step(self, value):
        self._pulse = float(value)
        self.update()

    def _trigger_pulse(self):
        if not is_motion_enabled(self):
            return
        now = time.monotonic()
        if now - self._last_pulse_t < 0.35:
            return
        self._last_pulse_t = now
        self._pulse_anim.stop()
        self._pulse_anim.setStartValue(1.0)
        self._pulse_anim.setEndValue(0.0)
        self._pulse_anim.start()

    def enterEvent(self, event):
        self._hovered = True
        self.update()
        super().enterEvent(event)

    def leaveEvent(self, event):
        self._hovered = False
        self.update()
        super().leaveEvent(event)

    def hideEvent(self, event):
        if self._pulse_anim.state() == QVariantAnimation.State.Running:
            self._pulse_anim.stop()
            self._pulse = 0.0
        super().hideEvent(event)

    def set_value(self, text, unit=None, tone=""):
        """@brief 更新数值文本与语义色调。
        @param text 已格式化的数值文本；None 或空串回退到占位符。
        @param unit 新的单位文本；None 表示保持原单位。
        @param tone 语义色调，取 ok/warn/danger/空字符串。
        """
        rendered = text if text not in (None, "") else self._placeholder
        was_placeholder = self._last_text == self._placeholder
        text_changed = rendered != self._last_text
        self._last_text = rendered
        self.value.setText(rendered)
        if unit is not None:
            self.unit.setText(unit)
        tone_changed = tone != self._tone
        if tone != self._tone:
            self._tone = tone
            self.value.setProperty("tone", tone)
            self.value.style().unpolish(self.value)
            self.value.style().polish(self.value)
            self.update()
        if tone_changed or (text_changed and was_placeholder and rendered != self._placeholder):
            self._trigger_pulse()

    def _accent_color(self):
        bg = self.palette().window().color()
        dark = bg.lightness() < 128
        t = theme.tokens(dark)
        mapping = {
            "ok": t["ok"],
            "warn": t["warn"],
            "danger": t["danger"],
        }
        return QColor(mapping.get(self._tone, t["accent"]))

    def paintEvent(self, event):
        super().paintEvent(event)
        if not self._tone and not self._hovered and self._pulse <= 0.01:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        accent = self._accent_color()
        if self._pulse > 0.01:
            flash = QColor(accent)
            flash.setAlpha(int(self._pulse * 28))
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(flash)
            p.drawRoundedRect(QRectF(self.rect()).adjusted(1.0, 1.0, -1.0, -1.0), 7.0, 7.0)
        bar_alpha = 215 if self._tone else (165 if self._hovered else int(self._pulse * 170))
        if bar_alpha > 0:
            bar = QColor(accent)
            bar.setAlpha(bar_alpha)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(bar)
            h = max(10.0, self.height() - 14.0)
            p.drawRoundedRect(QRectF(2.5, (self.height() - h) * 0.5, 3.0, h), 1.5, 1.5)


class AttitudeView(QWidget):
    """@brief 以人工地平线表现横滚和俯仰，并标注俯仰刻度。
    @note angles 为度制 roll、pitch、yaw；可见窗口下做 60fps 阻尼平滑插值，离屏/无动画环境即时对齐。
    """

    def __init__(self):
        """@brief 初始化等待姿态状态和最小显示尺寸。
        """
        super().__init__()
        self.setMinimumSize(230, 210)
        self._angles = None
        self._display_roll = 0.0
        self._display_pitch = 0.0
        self._display_yaw = 0.0
        self._has_display = False
        self._last_step_t = time.monotonic()
        self._smooth_timer = QTimer(self)
        self._smooth_timer.setInterval(16)
        self._smooth_timer.timeout.connect(self._step_smooth)
        self.dark = False

    @property
    def angles(self):
        return self._angles

    @angles.setter
    def angles(self, value):
        if value is None:
            self._angles = None
            self._has_display = False
            self._display_roll = 0.0
            self._display_pitch = 0.0
            self._display_yaw = 0.0
            self.stop()
            self.update()
            return
        vals = [float(v) for v in value]
        self._angles = vals
        target_roll = vals[0] if len(vals) > 0 else 0.0
        target_pitch = vals[1] if len(vals) > 1 else 0.0
        target_yaw = vals[2] if len(vals) > 2 else 0.0
        if not self._has_display or not is_motion_enabled(self):
            self._display_roll = target_roll
            self._display_pitch = target_pitch
            self._display_yaw = target_yaw
            self._has_display = True
            self.stop()
            self.update()
            return
        if not self._smooth_timer.isActive():
            self._last_step_t = time.monotonic()
            self._smooth_timer.start()

    @staticmethod
    def _angle_delta(current, target):
        return (target - current + 180.0) % 360.0 - 180.0

    def _step_smooth(self):
        if not self._angles or not is_motion_enabled(self):
            if self._angles:
                self._display_roll = self._angles[0]
                self._display_pitch = self._angles[1] if len(self._angles) > 1 else 0.0
                self._display_yaw = self._angles[2] if len(self._angles) > 2 else 0.0
            self.stop()
            self.update()
            return
        now = time.monotonic()
        dt = min(0.08, max(0.004, now - self._last_step_t))
        self._last_step_t = now
        alpha = 1.0 - math.exp(-dt * 15.0)
        t_roll = self._angles[0]
        t_pitch = self._angles[1] if len(self._angles) > 1 else 0.0
        t_yaw = self._angles[2] if len(self._angles) > 2 else 0.0
        dr = self._angle_delta(self._display_roll, t_roll)
        dp = t_pitch - self._display_pitch
        dy = self._angle_delta(self._display_yaw, t_yaw)
        if abs(dr) < 0.05 and abs(dp) < 0.05 and abs(dy) < 0.08:
            self._display_roll = t_roll
            self._display_pitch = t_pitch
            self._display_yaw = t_yaw
            self.stop()
        else:
            self._display_roll += dr * alpha
            self._display_pitch += dp * alpha
            self._display_yaw = (self._display_yaw + dy * alpha) % 360.0
        self.update()

    def stop(self):
        if self._smooth_timer.isActive():
            self._smooth_timer.stop()

    def hideEvent(self, event):
        self.stop()
        super().hideEvent(event)

    def closeEvent(self, event):
        self.stop()
        super().closeEvent(event)

    def set_theme(self, dark):
        """@brief 切换深浅主题并重绘。
        @param dark 为真表示深色主题。
        """
        self.dark = dark
        self.update()

    def paintEvent(self, event):
        """@brief 在圆形裁剪区内旋转天空地面，再画固定机体标记与俯仰刻度。
        @note 横滚对背景取反角；俯仰每 45°移动一个圆半径并限幅，属于示意显示映射。
        """
        t = theme.tokens(self.dark)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        r = min(w, h) * 0.40
        p.translate(w / 2, h / 2)

        # 外圈柔和底晕
        outer_halo = QRadialGradient(QPointF(0, 0), r * 1.12)
        halo_col = QColor(t["accent"])
        halo_col.setAlpha(28 if self._angles else 10)
        outer_halo.setColorAt(0.84, halo_col)
        outer_halo.setColorAt(1.0, QColor(halo_col.red(), halo_col.green(), halo_col.blue(), 0))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(outer_halo)
        p.drawEllipse(QPointF(0, 0), r * 1.12, r * 1.12)

        path = QPainterPath()
        path.addEllipse(QPointF(0, 0), r, r)
        # 1. 把坐标原点移到仪表中心并裁剪成圆，背景可以超出仪表而不溢出。
        p.setClipPath(path)
        roll, pitch = (
            (self._display_roll, self._display_pitch)
            if self._angles
            else (0.0, 0.0)
        )
        p.rotate(-roll)
        # 2. 机体标记固定，反向旋转地平线表现横滚，再用上下平移表现俯仰。
        horizon = max(-r, min(r, pitch * r / 45))
        sky_grad = QLinearGradient(QPointF(0, horizon - r * 1.4), QPointF(0, horizon))
        if self.dark:
            sky_grad.setColorAt(0.0, QColor("#122c47"))
            sky_grad.setColorAt(1.0, QColor("#2b6696"))
        else:
            sky_grad.setColorAt(0.0, QColor("#1c5e99"))
            sky_grad.setColorAt(1.0, QColor("#59a3d8"))
        ground_grad = QLinearGradient(QPointF(0, horizon), QPointF(0, horizon + r * 1.4))
        if self.dark:
            ground_grad.setColorAt(0.0, QColor("#6b5132"))
            ground_grad.setColorAt(1.0, QColor("#3a2b1a"))
        else:
            ground_grad.setColorAt(0.0, QColor("#a97e4c"))
            ground_grad.setColorAt(1.0, QColor("#6e502d"))
        p.fillRect(QRectF(-r * 3, -r * 3, r * 6, r * 3 + horizon), sky_grad)
        p.fillRect(QRectF(-r * 3, horizon, r * 6, r * 3), ground_grad)
        # 3. 每 10° 画一条俯仰刻度线，20 的倍数加长并在左侧标注角度。
        for step in range(-40, 50, 10):
            offset = horizon + step * r / 45
            if abs(offset) > r - 6:
                continue
            long = step % 20 == 0
            half = r * (0.55 if long else 0.30)
            p.setPen(QPen(QColor(255, 255, 255, 175 if long else 125), 1.5 if long else 1.0))
            p.drawLine(QPointF(-half, offset), QPointF(half, offset))
            if long and step != 0:
                p.setFont(QFont("Microsoft YaHei UI", FONT_TINY))
                p.setPen(QColor(255, 255, 255, 215))
                p.drawText(
                    QRectF(-r * 0.95, offset - 8, r * 0.36, 16),
                    Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                    f"{abs(step)}",
                )
        p.setPen(QPen(QColor(255, 255, 255, 235), 2.0))
        p.drawLine(QPointF(-r * 2, horizon), QPointF(r * 2, horizon))

        # 顶部随横滚旋转的金色倾角三角指针
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#f5c84c"))
        bank_tri = QPolygonF(
            [
                QPointF(0.0, -r + 3.0),
                QPointF(-5.5, -r + 12.5),
                QPointF(5.5, -r + 12.5),
            ]
        )
        p.drawPolygon(bank_tri)

        # 4. 抵消背景旋转后绘制机体标记，使观察者始终以机体为参照。
        p.rotate(roll)
        # 柔和表盘球面边缘暗角 + 顶部微反光
        vignette = QRadialGradient(QPointF(0, 0), r)
        vignette.setColorAt(0.72, QColor(0, 0, 0, 0))
        vignette.setColorAt(1.0, QColor(8, 14, 24, 95 if self.dark else 58))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(vignette)
        p.drawEllipse(QPointF(0, 0), r, r)

        sheen = QLinearGradient(QPointF(0, -r), QPointF(0, -r * 0.15))
        sheen.setColorAt(0.0, QColor(255, 255, 255, 36 if not self.dark else 24))
        sheen.setColorAt(1.0, QColor(255, 255, 255, 0))
        p.setBrush(sheen)
        p.drawEllipse(QRectF(-r * 0.82, -r * 0.96, r * 1.64, r * 0.78))

        wing_pen = QPen(QColor("#f5c84c"), 3.0)
        wing_pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(wing_pen)
        p.drawLine(QPointF(-r * 0.62, 0), QPointF(-r * 0.20, 0))
        p.drawLine(QPointF(-r * 0.20, 0), QPointF(-r * 0.20, 7))
        p.drawLine(QPointF(r * 0.20, 0), QPointF(r * 0.62, 0))
        p.drawLine(QPointF(r * 0.20, 0), QPointF(r * 0.20, 7))
        p.setBrush(QColor("#f5c84c"))
        p.drawEllipse(QPointF(0, 0), 4, 4)

        if self._angles and len(self._angles) >= 3 and r >= 68:
            hdg = int(round(self._display_yaw)) % 360
            pill = QRectF(-34, r * 0.56, 68, 20)
            p.setPen(QPen(QColor(255, 255, 255, 65), 1.0))
            p.setBrush(QColor(15, 23, 36, 175))
            p.drawRoundedRect(pill, 10, 10)
            p.setPen(QColor(240, 246, 255))
            p.setFont(QFont("Microsoft YaHei UI", FONT_TINY, QFont.Weight.DemiBold))
            p.drawText(pill, Qt.AlignmentFlag.AlignCenter, f"HDG {hdg:03d}°")
        p.setClipping(False)
        # 5. 顶部横滚指针指示当前倾角，刻度每 30° 一格。
        p.setPen(QPen(QColor(t["ink_muted"]), 1.4))
        for angle in range(-60, 61, 30):
            p.save()
            p.rotate(angle)
            p.drawLine(QPointF(0, -r - 4), QPointF(0, -r + (8 if angle == 0 else 4)))
            p.restore()
        p.setPen(QPen(QColor(t["border_strong"]), 2.8))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(QPointF(0, 0), r, r)
        p.setPen(QPen(QColor(255, 255, 255, 45 if not self.dark else 26), 1.0))
        p.drawEllipse(QPointF(0, 0), r - 1.5, r - 1.5)
        if not self._angles:
            p.setPen(QColor(t["ink_muted"]))
            p.setFont(QFont("Microsoft YaHei UI", 11))
            p.drawText(
                QRectF(-r, r * 0.45, r * 2, 30),
                Qt.AlignmentFlag.AlignCenter,
                "等待姿态数据",
            )
