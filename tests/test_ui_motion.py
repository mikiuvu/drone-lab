"""@file test_ui_motion.py
@brief 桌面端动效原语、姿态平滑插值与地图交互的回归测试。
"""

from unittest.mock import patch

import pytest
from PySide6.QtCore import QEvent, QPointF, Qt
from PySide6.QtGui import QMouseEvent
from PySide6.QtWidgets import QApplication, QLabel, QTabWidget, QVBoxLayout, QWidget

from app.onboard_panel import ArmorVisionCanvas, OnboardPanel, RealArenaMap
from app.simulation_panel import GazeboPanel, LocalizationMap
from app.ui_motion import (
    AnimatedTabBar,
    PulseDot,
    SmoothDrawer,
    apply_pointing_cursors,
    fade_in_widget,
)
from app.widgets import AttitudeView, StatTile


@pytest.fixture(scope="module")
def qt():
    return QApplication.instance() or QApplication([])


def test_animated_tab_bar_syncs_and_paints(qt):
    tabs = QTabWidget()
    bar = AnimatedTabBar(tabs)
    tabs.setTabBar(bar)
    tabs.addTab(QWidget(), "真机调试")
    tabs.addTab(QWidget(), "多机仿真")
    tabs.resize(480, 220)
    tabs.setCurrentIndex(1)
    bar.set_theme(True)
    assert not tabs.grab().isNull()
    assert bar._indicator_width > 0
    bar.stop()
    tabs.deleteLater()


def test_pulse_dot_stays_idle_when_not_pulsing_and_stops_cleanly(qt):
    dot = PulseDot("muted", False)
    dot.set_state("ok", True)
    assert dot.tone == "ok" and dot.pulsing
    dot.set_theme(True)
    assert not dot.grab().isNull()
    dot.set_state("muted", False)
    assert not dot._timer.isActive()
    dot.stop()
    dot.deleteLater()


def test_smooth_drawer_toggles_visibility_deterministically(qt):
    host = QWidget()
    layout = QVBoxLayout(host)
    content = QLabel("抽屉内容")
    content.setMinimumHeight(48)
    content.hide()
    layout.addWidget(content)
    drawer = SmoothDrawer(content, max_height=120)
    drawer.set_open(True)
    assert not content.isHidden()
    drawer.set_open(False)
    assert content.isHidden()
    drawer.stop()
    host.deleteLater()


def test_stat_tile_and_attitude_view_smooth_and_snap(qt):
    tile = StatTile("横滚 Roll", "°")
    tile.resize(160, 64)
    tile.set_value("12.3", tone="ok")
    assert tile.value.text() == "12.3"
    assert not tile.grab().isNull()
    tile.deleteLater()

    view = AttitudeView()
    view.resize(300, 260)
    # 离屏/非可见环境即时对齐目标角度，保持截图与单测确定性
    view.angles = [15.0, -8.5, 42.0]
    assert view._display_roll == pytest.approx(15.0)
    assert view._display_pitch == pytest.approx(-8.5)
    assert not view._smooth_timer.isActive()
    assert not view.grab().isNull()

    # 模拟真实交互窗口启用平滑阻尼时，单步逼近并自动停表
    with patch("app.widgets.is_motion_enabled", return_value=True):
        view.angles = [35.0, 10.0, 90.0]
        assert view._smooth_timer.isActive()
        view._step_smooth()
        assert 15.0 < view._display_roll < 35.0
        view.stop()
        assert not view._smooth_timer.isActive()
    view.deleteLater()


def test_localization_map_zoom_hover_and_arena_canvas(qt):
    lmap = LocalizationMap()
    lmap.resize(520, 420)
    full_bounds = lmap.view_bounds()
    lmap.toggle_center()
    assert lmap.center_zoom
    assert lmap.view_bounds() == (-2.5, 2.5, -2.5, 2.5)
    assert lmap.view_bounds() != full_bounds
    # 模拟鼠标悬停中心并绘制十字与坐标浮标
    center = QPointF(lmap.width() * 0.5, lmap.height() * 0.5)
    move_ev = QMouseEvent(
        QEvent.Type.MouseMove,
        center,
        center,
        Qt.MouseButton.NoButton,
        Qt.MouseButton.NoButton,
        Qt.KeyboardModifier.NoModifier,
    )
    lmap.mouseMoveEvent(move_ev)
    assert lmap._hover_world is not None
    assert not lmap.grab().isNull()
    lmap.stop()
    lmap.deleteLater()

    arena = RealArenaMap()
    arena.resize(440, 360)
    arena.update_localization({"position_m": [0.2, 0.3, 1.0], "yaw_rad": 0.4, "xy_valid": True})
    arena.update_localization({"position_m": [0.8, 0.6, 1.0], "yaw_rad": 0.6, "xy_valid": True})
    assert not arena.grab().isNull()
    arena.deleteLater()

    vision = ArmorVisionCanvas()
    vision.resize(480, 360)
    assert not vision.grab().isNull()
    vision.deleteLater()


def test_panels_wire_animated_controls_and_shutdown_cleanly(qt, tmp_path):
    panel = GazeboPanel(tmp_path)
    panel.timer.stop()
    assert isinstance(panel.status_tab_bar, AnimatedTabBar)
    assert isinstance(panel.status_dot, PulseDot)
    assert panel.shutdown()
    panel.deleteLater()

    onboard = OnboardPanel(tmp_path)
    assert isinstance(onboard.status_dot, PulseDot)
    assert onboard.shutdown()
    onboard.deleteLater()

    w = QWidget()
    apply_pointing_cursors(w)
    fade_in_widget(w)
    w.deleteLater()
