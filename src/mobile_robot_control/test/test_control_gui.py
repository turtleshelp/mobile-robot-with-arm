# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Keyboard handling of the control GUI, offscreen and without ROS: the
window talks to a stub node that records what it would publish."""

import importlib.util
import json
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
                     'gripper_pub', 'home_pub', 'assist_pub', 'calib_pub',
                     'sens_pub', 'voice_pub'):
            setattr(self, name, Recorder())
        self.state = dict(
            mode='keyboard', webcam=None, camera=None, gesture={},
            joints=list(K.HOME), gripper=0.019, wheels=(0.0, 0.0),
            mission='ready', held=False, max_speed=0.15, map_msg=None,
            voice={}, release_hint='')
        self.pose = (0.0, 0.0, 0.0)

    def robot_pose(self):
        return self.pose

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


def make_map():
    from nav_msgs.msg import OccupancyGrid
    m = OccupancyGrid()
    m.info.width, m.info.height, m.info.resolution = 120, 100, 0.05
    m.info.origin.position.x, m.info.origin.position.y = -2.98, -2.49
    data = [0] * (120 * 100)
    for i in range(120):                      # walls top and bottom
        data[i] = data[99 * 120 + i] = 100
    m.data = data
    return m


def test_assist_buttons_send_requests_with_return_mode(win):
    w, node = win
    node.state['mode'] = 'gesture'
    w.assist({'task': 'grab'})
    req = json.loads(node.assist_pub.msgs[-1].data)
    assert req == {'task': 'grab', 'return_mode': 'gesture'}
    node.state['mode'] = 'auto'
    w.assist({'task': 'place'})
    assert json.loads(node.assist_pub.msgs[-1].data)['return_mode'] == \
        'stopped'


def test_map_click_and_drag_sets_goal(win):
    w, node = win
    node.state['map_msg'] = make_map()
    w.tick()
    m = w.map
    assert m.grid is not None
    # Pixel <-> map round trip
    p = m.to_px(1.0, -0.5)
    x, y = m.to_map(p)
    assert abs(x - 1.0) < 1e-6 and abs(y + 0.5) < 1e-6
    # Click at (1, -0.5), drag towards +y: heading pi/2
    start = m.to_px(1.0, -0.5)
    end = m.to_px(1.0, 0.5)
    QtTest.QTest.mousePress(m, Qt.LeftButton, Qt.NoModifier,
                            start.toPoint())
    QtTest.QTest.mouseMove(m, end.toPoint())
    QtTest.QTest.mouseRelease(m, Qt.LeftButton, Qt.NoModifier,
                              end.toPoint())
    gx, gy, gyaw = m.goal
    assert abs(gx - 1.0) < 0.05 and abs(gy + 0.5) < 0.05
    assert abs(gyaw - math.pi / 2) < 0.1

    node.state['mode'] = 'keyboard'
    w.drive_to_goal()
    req = json.loads(node.assist_pub.msgs[-1].data)
    assert req['task'] == 'goto' and req['return_mode'] == 'keyboard'
    assert abs(req['x'] - gx) < 1e-9 and abs(req['yaw'] - gyaw) < 1e-9


def test_drive_to_goal_without_goal_does_nothing(win):
    w, node = win
    w.map.goal = None
    w.drive_to_goal()
    assert node.assist_pub.msgs == []


def test_calibrate_button_and_sensitivity_slider(win):
    w, node = win
    btn = [b for b in w.guide.findChildren(QtWidgets.QPushButton)
           if b.text() == 'Calibrate hands'][0]
    btn.click()
    assert len(node.calib_pub.msgs) == 1
    w.guide.sens.setValue(18)
    assert abs(node.sens_pub.msgs[-1].data - 1.8) < 1e-6


def test_guide_shows_calibration_progress(win):
    w, _node = win
    w.guide.update_live('gesture', {'calib': 'calibrating, 2 s: hold both '
                                    'hands open, relaxed and still',
                                    'sensitivity': 1.4})
    assert w.guide.live.text().startswith('Calibrating, 2 s')
    assert w.guide.sens.value() == 14


def test_voice_switch_and_heard_command(win):
    import time
    w, node = win
    w.voice_box.setChecked(False)
    assert node.voice_pub.msgs[-1].data is False
    node.state['voice'] = {'mic': 'listening', 'heard': 'robot grab',
                           'did': 'Auto grab', 'time': time.time()}
    w.tick()
    assert 'robot grab' in w.heard.text() and 'Auto grab' in w.heard.text()
    node.state['voice'] = {'mic': 'microphone not available'}
    w.tick()
    assert 'not available' in w.heard.text()


def test_release_hint_notice(win):
    w, node = win
    w.tick()
    assert not w.notice.isVisibleTo(w)
    node.state['release_hint'] = 'Release only above a pedestal'
    w.tick()
    assert w.notice.isVisibleTo(w) and 'pedestal' in w.notice.text()
    node.state['release_hint'] = ''
    w.tick()
    assert not w.notice.isVisibleTo(w)
