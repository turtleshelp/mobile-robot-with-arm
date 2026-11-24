# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Keyboard handling of the control GUI, offscreen and without ROS: the
window talks to a stub node that records what it would publish."""

import importlib.util
import math
import os
import pathlib

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
QtCore = pytest.importorskip('PySide6.QtCore')
QtTest = pytest.importorskip('PySide6.QtTest')
QtWidgets = pytest.importorskip('PySide6.QtWidgets')
pytest.importorskip('rclpy')

from mobile_robot_control import arm_kinematics as K  # noqa: E402

Qt = QtCore.Qt

SCRIPT = pathlib.Path(__file__).parents[1] / 'scripts' / 'control_gui.py'
spec = importlib.util.spec_from_file_location('control_gui', SCRIPT)
gui = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gui)


class Recorder:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class StubNode:
    def __init__(self):
        for name in ('mode_pub', 'speed_pub', 'cmd_pub', 'target_pub',
                     'gripper_pub', 'home_pub'):
            setattr(self, name, Recorder())
        self.state = dict(
            mode='keyboard', webcam=None, camera=None, gesture={},
            joints=list(K.HOME), gripper=0.019, wheels=(0.0, 0.0),
            mission='ready', held=False, max_speed=0.15)

    def snapshot(self):
        return dict(self.state)


@pytest.fixture(scope='module')
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


@pytest.fixture
def win(app):
    node = StubNode()
    w = gui.ControlWindow(node)
    w.timer.stop()               # drive ticks by hand
    w.show()
    w.tick()
    return w, node


def press(w, key):
    QtTest.QTest.keyPress(w, key)


def release(w, key):
    QtTest.QTest.keyRelease(w, key)


def test_drive_keys(win):
    w, node = win
    press(w, Qt.Key_W)
    press(w, Qt.Key_A)
    w.tick()
    cmd = node.cmd_pub.msgs[-1]
    assert cmd.linear.x == 1.0 and cmd.angular.z == 1.0
    release(w, Qt.Key_W)
    release(w, Qt.Key_A)
    w.tick()
    cmd = node.cmd_pub.msgs[-1]
    assert cmd.linear.x == 0.0 and cmd.angular.z == 0.0


def test_arm_keys_move_target_from_current_pose(win):
    w, node = win
    w.tick()
    start = node.target_pub.msgs[-1].point
    hx, hy, hz, _ = K.fk(K.HOME)
    assert math.isclose(start.z, hz, abs_tol=1e-6)   # no jump on entry

    press(w, Qt.Key_I)
    for _ in range(10):
        w.tick()
    release(w, Qt.Key_I)
    up = node.target_pub.msgs[-1].point
    assert up.z > start.z + 0.02                      # 0.08 m/s * 0.5 s


def test_space_toggles_gripper_and_esc_stops(win):
    w, node = win
    press(w, Qt.Key_Space)
    w.tick()
    assert node.gripper_pub.msgs[-1].data is True
    press(w, Qt.Key_Space)
    w.tick()
    assert node.gripper_pub.msgs[-1].data is False
    press(w, Qt.Key_Escape)
    assert node.mode_pub.msgs[-1].data == 'stopped'


def test_focus_loss_releases_keys(win):
    w, node = win
    from PySide6.QtGui import QFocusEvent
    press(w, Qt.Key_W)
    w.focusOutEvent(QFocusEvent(QtCore.QEvent.FocusOut))
    w.tick()
    assert node.cmd_pub.msgs[-1].linear.x == 0.0


def test_guide_highlights_current_gesture(win):
    w, node = win
    g = w.guide
    g.update_live('gesture', {'left': 'open', 'drive': [0.6, 0.0],
                              'right': 'pinch', 'camera': 'ok'})
    on = {k: r.property('on') for k, r in g.rows.items() if r.property('on')}
    assert on == {'l_fwd': 'left', 'r_pinch': 'right', 'r_move': 'right'}
    assert 'left hand open' in g.live.text()

    g.update_live('gesture', {'left': 'fist', 'right': 'none',
                              'drive': [0, 0], 'camera': 'ok'})
    on = {k: r.property('on') for k, r in g.rows.items() if r.property('on')}
    assert on == {'l_fist': 'stop'}
    assert 'right hand not in view' in g.live.text()

    g.update_live('keyboard', {'left': 'open', 'drive': [0.6, 0]})
    assert not any(r.property('on') for r in g.rows.values())


def test_no_keyboard_commands_outside_keyboard_mode(win):
    w, node = win
    node.state['mode'] = 'auto'
    n = len(node.cmd_pub.msgs)
    press(w, Qt.Key_W)
    w.tick()
    assert len(node.cmd_pub.msgs) == n
