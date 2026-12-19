"""@file ui_motion.py
@brief 桌面端轻动效与状态反馈组件：滑动标签指示条、呼吸状态灯、平滑折叠抽屉与轻量淡入过渡。
所有动画仅在窗口可见且非离屏渲染时运行，隐藏或关闭时自动停表，避免空闲 CPU 占用。
"""

import math
import time

from PySide6.QtCore import (
    QEasingCurve,
    QObject,
    QPointF,
    QPropertyAnimation,
    QRectF,
    Qt,
    QTimer,
    QVariantAnimation,
)
from PySide6.QtGui import QColor, QPainter, QPen, QRadialGradient
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QGraphicsOpacityEffect,
    QPushButton,
    QRadioButton,
    QSlider,
    QTabBar,
    QWidget,
)

from . import theme

_HEADLESS_PLATFORMS = {"offscreen", "minimal", "minimalegl"}
_ACTIVE_FADES = {}


def is_motion_enabled(widget=None) -> bool:
    """@brief 判断当前环境与控件状态是否适合播放界面动画。
    @note 离屏测试或控件未显示时跳过过渡动画，保持测试与截图的即时确定性。
    """
    app = QApplication.instance()
    if app is not None and app.platformName().lower() in _HEADLESS_PLATFORMS:
        return False
    if widget is not None and not widget.isVisible():
        return False
    return True


def apply_pointing_cursors(root: QWidget) -> None:
    """@brief 为指定容器下的可点击控件统一设置手型指针。"""
    if root is None:
        return
    types = (QPushButton, QCheckBox, QRadioButton, QComboBox, QSlider, QTabBar)
    for child in root.findChildren(QWidget):
        if isinstance(child, types):
            child.setCursor(Qt.CursorShape.PointingHandCursor)


def fade_in_widget(widget: QWidget, duration_ms: int = 160, start_opacity: float = 0.78) -> None:
    """@brief 对刚切换显示的页面施加轻量淡入过渡，结束后移除图形特效避免影响自绘性能。"""
    if widget is None or not is_motion_enabled(widget):
        return
    key = id(widget)
    prev = _ACTIVE_FADES.pop(key, None)
    if prev is not None:
        prev.stop()
    effect = QGraphicsOpacityEffect(widget)
    effect.setOpacity(start_opacity)
    widget.setGraphicsEffect(effect)
    anim = QPropertyAnimation(effect, b"opacity", widget)
    anim.setDuration(max(60, int(duration_ms)))
    anim.setStartValue(float(start_opacity))
    anim.setEndValue(1.0)
    anim.setEasingCurve(QEasingCurve.Type.OutCubic)

    def _cleanup():
        if _ACTIVE_FADES.get(key) is anim:
            _ACTIVE_FADES.pop(key, None)
        try:
            if widget.graphicsEffect() is effect:
                widget.setGraphicsEffect(None)
        except RuntimeError:
            pass

    anim.finished.connect(_cleanup)
    widget.destroyed.connect(lambda _obj=None, k=key: _ACTIVE_FADES.pop(k, None))
    _ACTIVE_FADES[key] = anim
    anim.start(QPropertyAnimation.DeletionPolicy.DeleteWhenStopped)


class AnimatedTabBar(QTabBar):
    """@brief 带底部平滑滑动高亮条与悬停柔光反馈的标签栏。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.dark = False
        self._indicator_left = 0.0
        self._indicator_width = 0.0
        self._indicator_ready = False
        self._hover_index = -1
        self.setMouseTracking(True)
        self.setDrawBase(False)
        self.setCursor(Qt.CursorShape.PointingHandCursor)

        self._anim = QVariantAnimation(self)
        self._anim.setDuration(220)
        self._anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        self._anim.valueChanged.connect(self._on_anim_step)
        self._anim_start = (0.0, 0.0)
        self._anim_end = (0.0, 0.0)
        self.currentChanged.connect(self._animate_to_current)

    def set_theme(self, dark: bool) -> None:
        self.dark = bool(dark)
        self.update()

    def stop(self) -> None:
        if self._anim.state() == QVariantAnimation.State.Running:
            self._anim.stop()

    def _target_span(self, index: int):
        if index < 0 or index >= self.count():
            return 0.0, 0.0
        rect = self.tabRect(index)
        inset = min(14.0, max(6.0, rect.width() * 0.16))
        return float(rect.left()) + inset, max(12.0, float(rect.width()) - 2.0 * inset)

    def _sync_immediately(self) -> None:
        left, width = self._target_span(self.currentIndex())
        self._indicator_left = left
        self._indicator_width = width
        self._indicator_ready = width > 0
        self.update()

    def _animate_to_current(self, index: int) -> None:
        end_left, end_width = self._target_span(index)
        if end_width <= 0:
            self._indicator_ready = False
            self.update()
            return
        if not self._indicator_ready or not is_motion_enabled(self):
            self._indicator_left = end_left
            self._indicator_width = end_width
            self._indicator_ready = True
            self.update()
            return
        self._anim.stop()
        self._anim_start = (self._indicator_left, self._indicator_width)
        self._anim_end = (end_left, end_width)
        self._anim.setStartValue(0.0)
        self._anim.setEndValue(1.0)
        self._anim.start()

    def _on_anim_step(self, progress) -> None:
        t = float(progress)
        s_left, s_width = self._anim_start
        e_left, e_width = self._anim_end
        self._indicator_left = s_left + (e_left - s_left) * t
        self._indicator_width = s_width + (e_width - s_width) * t
        self._indicator_ready = True
        self.update()

    def tabLayoutChange(self) -> None:
        super().tabLayoutChange()
        if self._anim.state() != QVariantAnimation.State.Running:
            self._sync_immediately()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if self._anim.state() != QVariantAnimation.State.Running:
            self._sync_immediately()

    def showEvent(self, event) -> None:
        super().showEvent(event)
        self._sync_immediately()

    def hideEvent(self, event) -> None:
        self.stop()
        super().hideEvent(event)

    def mouseMoveEvent(self, event) -> None:
        idx = self.tabAt(event.position().toPoint())
        if idx != self._hover_index:
            self._hover_index = idx
            self.update()
        super().mouseMoveEvent(event)

    def leaveEvent(self, event) -> None:
        if self._hover_index != -1:
            self._hover_index = -1
            self.update()
        super().leaveEvent(event)

    def paintEvent(self, event) -> None:
        super().paintEvent(event)
        if self.count() == 0:
            return
        if not self._indicator_ready:
            left, width = self._target_span(self.currentIndex())
            if width > 0:
                self._indicator_left, self._indicator_width = left, width
                self._indicator_ready = True
        if not self._indicator_ready:
            return

        t = theme.tokens(self.dark)
        accent = QColor(t["accent"])
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(Qt.PenStyle.NoPen)

        # 悬停未选中页签时画一条淡淡的引导线，增强指针经过反馈
        if 0 <= self._hover_index < self.count() and self._hover_index != self.currentIndex():
            h_left, h_width = self._target_span(self._hover_index)
            if h_width > 0:
                hover_col = QColor(accent)
                hover_col.setAlpha(72 if self.dark else 58)
                p.setBrush(hover_col)
                p.drawRoundedRect(QRectF(h_left, self.height() - 2.5, h_width, 2.0), 1.0, 1.0)

        # 当前页签底部柔光与实心滑块
        glow = QColor(accent)
        glow.setAlpha(70 if self.dark else 42)
        p.setBrush(glow)
        p.drawRoundedRect(
            QRectF(self._indicator_left - 2.0, self.height() - 5.0, self._indicator_width + 4.0, 4.5),
            2.2,
            2.2,
        )
        p.setBrush(accent)
        p.drawRoundedRect(
            QRectF(self._indicator_left, self.height() - 3.2, self._indicator_width, 3.0),
            1.5,
            1.5,
        )


class PulseDot(QWidget):
    """@brief 轻量状态指示灯：运行或连接中呈呼吸脉冲扩散，空闲时完全停表零开销。"""

    def __init__(self, tone: str = "muted", pulsing: bool = False, parent=None):
        super().__init__(parent)
        self.setFixedSize(16, 16)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self.dark = False
        self._tone = tone
        self._pulsing = bool(pulsing)
        self._phase = 0.0
        self._last_t = time.monotonic()
        self._timer = QTimer(self)
        self._timer.setInterval(33)
        self._timer.timeout.connect(self._step)
        self._sync_timer()

    @property
    def tone(self) -> str:
        return self._tone

    @property
    def pulsing(self) -> bool:
        return self._pulsing

    def set_theme(self, dark: bool) -> None:
        self.dark = bool(dark)
        self.update()

    def set_state(self, tone: str, pulsing: bool = False) -> None:
        changed = (tone != self._tone) or (bool(pulsing) != self._pulsing)
        self._tone = tone
        self._pulsing = bool(pulsing)
        if not self._pulsing:
            self._phase = 0.0
        self._sync_timer()
        if changed:
            self.update()

    def stop(self) -> None:
        if self._timer.isActive():
            self._timer.stop()

    def _sync_timer(self) -> None:
        if self._pulsing and is_motion_enabled(self):
            if not self._timer.isActive():
                self._last_t = time.monotonic()
                self._timer.start()
        else:
            if self._timer.isActive():
                self._timer.stop()

    def _step(self) -> None:
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self._last_t))
        self._last_t = now
        self._phase = (self._phase + dt / 1.75) % 1.0
        self.update()

    def showEvent(self, event) -> None:
        super().showEvent(event)
        self._sync_timer()

    def hideEvent(self, event) -> None:
        self.stop()
        super().hideEvent(event)

    def closeEvent(self, event) -> None:
        self.stop()
        super().closeEvent(event)

    def _color(self) -> QColor:
        t = theme.tokens(self.dark)
        mapping = {
            "ok": t["ok"],
            "warn": t["warn"],
            "danger": t["danger"],
            "accent": t["accent"],
            "muted": t["ink_muted"],
        }
        return QColor(mapping.get(self._tone, t["ink_muted"]))

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        cx, cy = self.width() * 0.5, self.height() * 0.5
        base = self._color()

        if self._pulsing:
            # 扩散脉冲环
            ring_r = 3.2 + self._phase * 4.4
            ring_alpha = int(max(0.0, (1.0 - self._phase) ** 1.5) * 140)
            ring_col = QColor(base)
            ring_col.setAlpha(ring_alpha)
            p.setPen(QPen(ring_col, 1.35))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(QPointF(cx, cy), ring_r, ring_r)

            # 柔和外晕
            breath = 0.5 + 0.5 * math.sin(self._phase * math.tau)
            halo_r = 5.4 + breath * 1.1
            grad = QRadialGradient(QPointF(cx, cy), halo_r)
            inner_halo = QColor(base)
            inner_halo.setAlpha(int(95 + breath * 45))
            outer_halo = QColor(base)
            outer_halo.setAlpha(0)
            grad.setColorAt(0.0, inner_halo)
            grad.setColorAt(1.0, outer_halo)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(grad)
            p.drawEllipse(QPointF(cx, cy), halo_r, halo_r)

        # 核心圆点 + 轻微高光
        core_r = 3.3 if self._pulsing else 3.0
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(base)
        p.drawEllipse(QPointF(cx, cy), core_r, core_r)
        highlight = QColor(255, 255, 255, 130 if self._pulsing else 75)
        p.setBrush(highlight)
        p.drawEllipse(QPointF(cx - 0.9, cy - 0.9), 1.0, 1.0)


class SmoothDrawer(QObject):
    """@brief 为折叠面板提供平滑高度展开/收起过渡，并在离屏或隐藏场景下即时切换。"""

    def __init__(self, target: QWidget, max_height: int = 16777215, duration_ms: int = 185, parent=None):
        super().__init__(parent or target)
        self.target = target
        self.cap_height = int(max_height)
        self.duration_ms = int(duration_ms)
        self._saved_min_h = max(0, target.minimumHeight())
        self._target_open = not target.isHidden()
        self._anim = QPropertyAnimation(target, b"maximumHeight", self)
        self._anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        self._anim.finished.connect(self._on_finished)

    def _desired_height(self) -> int:
        hint = self.target.sizeHint().height()
        min_h = self._saved_min_h
        h = max(hint, min_h, 36)
        if self.cap_height < 16777215:
            h = min(h, self.cap_height)
        return h

    def set_open(self, opened: bool) -> None:
        opened = bool(opened)
        self._target_open = opened
        self._anim.stop()

        parent = self.target.parentWidget()
        animate = is_motion_enabled(parent if parent is not None else None)
        if not animate:
            self.target.setMinimumHeight(self._saved_min_h)
            self.target.setMaximumHeight(self.cap_height)
            self.target.setVisible(opened)
            return

        if opened:
            start_h = 0 if self.target.isHidden() else max(0, self.target.height())
            self.target.setMaximumHeight(self.cap_height)
            end_h = self._desired_height()
            if start_h >= end_h and not self.target.isHidden():
                self.target.setMinimumHeight(self._saved_min_h)
                self.target.setMaximumHeight(self.cap_height)
                return
            self.target.setMinimumHeight(0)
            self.target.setMaximumHeight(start_h)
            self.target.show()
            self._anim.setDuration(self.duration_ms)
            self._anim.setStartValue(start_h)
            self._anim.setEndValue(end_h)
            self._anim.start()
        else:
            if self.target.isHidden():
                self.target.setMinimumHeight(self._saved_min_h)
                self.target.setMaximumHeight(self.cap_height)
                return
            start_h = max(0, self.target.height())
            if start_h <= 2:
                self.target.hide()
                self.target.setMinimumHeight(self._saved_min_h)
                self.target.setMaximumHeight(self.cap_height)
                return
            self.target.setMinimumHeight(0)
            self._anim.setDuration(max(120, self.duration_ms - 25))
            self._anim.setStartValue(start_h)
            self._anim.setEndValue(0)
            self._anim.start()

    def _on_finished(self) -> None:
        if self._target_open:
            self.target.setMinimumHeight(self._saved_min_h)
            self.target.setMaximumHeight(self.cap_height)
        else:
            self.target.hide()
            self.target.setMinimumHeight(self._saved_min_h)
            self.target.setMaximumHeight(self.cap_height)

    def stop(self) -> None:
        if self._anim.state() == QPropertyAnimation.State.Running:
            self._anim.stop()
            self._on_finished()
