#!/usr/bin/env python3
# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Control GUI: switch between automatic and manual control, watch the
webcam hand tracking and the robot camera, and drive with the keyboard.

Keyboard mode (the window must have focus):
  W / S      drive forward / back      A / D   turn left / right
  I / K      arm up / down             J / L   swing arm left / right
  U / O      arm reach in / out        Space   close / open gripper
  H          arm home                  Esc     stop
"""

import json
import math
import sys
import threading

import numpy as np

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from geometry_msgs.msg import PointStamped, Twist
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Empty, Float32, String

from PySide6.QtCore import QPointF, QRectF, QSize, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton,
    QSizePolicy, QSlider, QVBoxLayout, QWidget,
)

from mobile_robot_control import arm_kinematics as K

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']

MODE_TEXT = {
    'stopped': 'Stopped',
    'auto': 'Automatic',
    'gesture': 'Manual: gestures',
    'keyboard': 'Manual: keyboard',
}

STYLE = """
QWidget { font-size: 12px; color: #2c2c2a; background: #faf9f5; }
QFrame#pane { background: #f1efe8; border-radius: 8px; }
QLabel#caption { color: #5f5e5a; font-size: 11px; background: transparent; }
QLabel#value { background: transparent; }
QLabel#video { background: #2c2c2a; border-radius: 8px; color: #b4b2a9; }
QPushButton { padding: 6px 10px; border: 1px solid #b4b2a9;
              border-radius: 8px; background: #ffffff; }
QPushButton:hover { background: #f1efe8; }
QPushButton[mode="true"]:checked { border: 2px solid #185fa5;
              background: #e6f1fb; color: #0c447c; font-weight: 600; }
QPushButton#stop { background: #e24b4a; color: #ffffff; border: none;
                   font-weight: 600; }
QPushButton#stop:hover { background: #a32d2d; }
"""


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class GuiNode(Node):
    """ROS side: keeps the latest data; the Qt side polls it."""

    def __init__(self):
        super().__init__('control_gui')
        self.lock = threading.Lock()
        self.mode = None
        self.webcam = None
        self.camera = None
        self.gesture = {}
        self.joints = None
        self.gripper = None
        self.wheels = (0.0, 0.0)
        self.mission = 'not running'
        self.held = False
        self.max_speed = None

        self.mode_pub = self.create_publisher(String,
                                              '/control_mode/request', 10)
        self.speed_pub = self.create_publisher(Float32, '/control/max_speed',
                                               latched())
        self.cmd_pub = self.create_publisher(Twist,
                                             '/teleop/keyboard/cmd_vel', 10)
        self.target_pub = self.create_publisher(
            PointStamped, '/teleop/keyboard/arm_target', 10)
        self.gripper_pub = self.create_publisher(
            Bool, '/teleop/keyboard/gripper', 10)
        self.home_pub = self.create_publisher(Empty, '/teleop/arm_home', 10)

        self.create_subscription(String, '/control_mode',
                                 lambda m: self._set('mode', m.data),
                                 latched())
        self.create_subscription(Float32, '/control/max_speed',
                                 lambda m: self._set('max_speed', m.data),
                                 latched())
        self.create_subscription(Bool, '/grasp/held',
                                 lambda m: self._set('held', m.data),
                                 latched())
        self.create_subscription(String, '/mission/state',
                                 lambda m: self._set('mission', m.data),
                                 latched())
        self.create_subscription(Image, '/gesture/image',
                                 lambda m: self._set('webcam', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/cube_detection/debug_image',
                                 lambda m: self._set('camera', m),
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/gesture/state',
                                 self._gesture_cb, 10)
        self.create_subscription(JointState, '/joint_states',
                                 self._joint_cb, 10)
        self.create_subscription(Twist, '/cmd_vel_robot', self._wheel_cb, 10)

    def _set(self, name, value):
        with self.lock:
            setattr(self, name, value)

    def _gesture_cb(self, msg):
        try:
            self._set('gesture', json.loads(msg.data))
        except ValueError:
            pass

    def _joint_cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        with self.lock:
            if all(j in pos for j in ARM_JOINTS):
                self.joints = [pos[j] for j in ARM_JOINTS]
            if 'gripper_left_joint' in pos:
                self.gripper = pos['gripper_left_joint']

    def _wheel_cb(self, msg):
        self._set('wheels', (msg.linear.x, msg.angular.z))

    def snapshot(self):
        with self.lock:
            return dict(
                mode=self.mode, webcam=self.webcam, camera=self.camera,
                gesture=dict(self.gesture), joints=self.joints,
                gripper=self.gripper, wheels=self.wheels,
                mission=self.mission, held=self.held,
                max_speed=self.max_speed)


def to_pixmap(msg, width, height):
    """The image scaled to fit (width, height), keeping its aspect."""
    if msg is None or msg.encoding not in ('rgb8', 'bgr8'):
        return None
    width, height = max(32, width), max(24, height)
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    arr = arr.reshape(msg.height, msg.step)[:, :msg.width * 3]
    arr = arr.reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        arr = arr[:, :, ::-1]
    arr = np.ascontiguousarray(arr)
    img = QImage(arr.data, msg.width, msg.height, msg.width * 3,
                 QImage.Format_RGB888).copy()
    return QPixmap.fromImage(img).scaled(
        width, height, Qt.KeepAspectRatio, Qt.SmoothTransformation)


class VideoLabel(QLabel):
    """Video view that always keeps the images' 4:3 shape, so there are
    no black bars around the picture."""

    ASPECT = 3.0 / 4.0

    def __init__(self, text):
        super().__init__(text)
        policy = QSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        policy.setHeightForWidth(True)
        self.setSizePolicy(policy)
        self.setMinimumWidth(240)

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, width):
        return int(round(width * self.ASPECT))

    def sizeHint(self):
        w = max(320, super().sizeHint().width())
        return QSize(w, self.heightForWidth(w))


class Pane(QFrame):

    def __init__(self, title):
        super().__init__()
        self.setObjectName('pane')
        # Never squeeze the status rows (their texts wrap)
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        self.setMinimumHeight(140)
        self.grid = QGridLayout(self)
        self.grid.setContentsMargins(10, 6, 10, 6)
        cap = QLabel(title)
        cap.setObjectName('caption')
        self.grid.addWidget(cap, 0, 0, 1, 2)
        self.rows = {}

    def row(self, key, label):
        r = len(self.rows) + 1
        name = QLabel(label)
        name.setObjectName('value')
        val = QLabel('-')
        val.setObjectName('value')
        val.setAlignment(Qt.AlignRight)
        val.setWordWrap(True)
        self.grid.addWidget(name, r, 0)
        self.grid.addWidget(val, r, 1)
        self.rows[key] = val

    def set(self, key, text):
        self.rows[key].setText(text)


GUIDE_STYLE = """
QFrame#guide { background: #ffffff; border: 1px solid #d3d1c7;
               border-radius: 10px; }
QLabel { background: transparent; }
QLabel#ghead { font-weight: 600; font-size: 12px; }
QLabel#gsub { color: #5f5e5a; font-size: 11px; }
QLabel#lefthead { font-weight: 600; color: #0f6e56; }
QLabel#righthead { font-weight: 600; color: #534ab7; }
QFrame#grow { border-radius: 8px; background: #faf9f5;
              border: 1px solid #f1efe8; }
QFrame#grow[on="left"] { background: #e1f5ee; border: 1px solid #5dcaa5; }
QFrame#grow[on="right"] { background: #eeedfe; border: 1px solid #afa9ec; }
QFrame#grow[on="stop"] { background: #faece7; border: 1px solid #f0997b; }
QLabel#gesture { font-weight: 600; font-size: 11px; }
QLabel#action { color: #444441; font-size: 11px; }
QLabel#live { color: #5f5e5a; font-size: 11px; }
"""

TEAL = ('#1D9E75', '#E1F5EE', '#085041')      # stroke, fill, dark
PURPLE = ('#7F77DD', '#EEEDFE', '#3C3489')
CORAL = ('#D85A30', '#FAECE7', '#712B13')

# (key, hand shape, motion, colors, gesture, what it does)
LEFT_ROWS = [
    ('l_fwd', 'open', 'up', TEAL, 'Move up', 'Drive forward'),
    ('l_back', 'open', 'down', TEAL, 'Move down', 'Drive backward'),
    ('l_turn', 'open', 'sideways', TEAL, 'Left / right', 'Turn'),
    ('l_still', 'open', 'still', TEAL, 'In the circle', 'Stand still'),
    ('l_fist', 'fist', 'none', CORAL, 'Fist', 'Stop the base'),
]
RIGHT_ROWS = [
    ('r_move', 'open', 'around', PURPLE, 'Move around',
     'Arm follows'),
    ('r_reach', 'open', 'closer', PURPLE, 'Closer / further',
     'Reach out / in'),
    ('r_pinch', 'pinch', 'none', PURPLE, 'Pinch', 'Grab (close)'),
    ('r_open', 'open', 'none', PURPLE, 'Open hand', 'Release (open)'),
    ('r_fist', 'fist', 'none', CORAL, 'Fist', 'Freeze the arm'),
]


class HandIcon(QWidget):
    """A drawn hand gesture (open hand, fist or pinch) with an arrow for
    the motion, so the guide reads without words."""

    def __init__(self, shape, motion, colors, size=58):
        super().__init__()
        self.shape, self.motion = shape, motion
        self.stroke, self.fill, self.dark = (QColor(c) for c in colors)
        self.setFixedSize(size, size)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        s = self.width() / 64.0
        p.scale(s, s)

        pen = QPen(self.dark, 1.6)
        pen.setJoinStyle(Qt.RoundJoin)
        p.setPen(pen)
        p.setBrush(self.fill)
        {'open': self._open, 'fist': self._fist,
         'pinch': self._pinch}[self.shape](p)
        self._motion(p)
        p.end()

    @staticmethod
    def _finger(p, x, top, bottom, w=6.0):
        p.drawRoundedRect(QRectF(x, top, w, bottom - top), w / 2, w / 2)

    def _open(self, p):
        for x, top in ((21, 14), (27.5, 11), (34, 12), (40.5, 16)):
            self._finger(p, x, top, 36)
        p.save()                                   # thumb, angled out
        p.translate(20, 40)
        p.rotate(-50)
        self._finger(p, -3, -15, 2, 6.5)
        p.restore()
        p.drawRoundedRect(QRectF(19, 30, 29, 22), 8, 8)

    def _fist(self, p):
        p.drawRoundedRect(QRectF(18, 20, 30, 30), 10, 10)
        for x in (24, 30.5, 37):                   # knuckle lines
            p.drawLine(QPointF(x + 2.5, 22), QPointF(x + 2.5, 31))
        p.drawRoundedRect(QRectF(17, 33, 22, 8), 4, 4)   # thumb across

    def _pinch(self, p):
        for x, top in ((29, 12), (35.5, 14), (42, 18)):
            self._finger(p, x, top, 36)
        p.drawRoundedRect(QRectF(22, 30, 27, 22), 8, 8)
        p.setBrush(Qt.NoBrush)                     # thumb + index ring
        ring = QPen(self.dark, 3.2)
        ring.setCapStyle(Qt.RoundCap)
        p.setPen(ring)
        p.drawEllipse(QRectF(12, 18, 15, 15))
        p.setPen(QPen(self.dark, 1.6))
        p.setBrush(self.fill)

    def _arrow(self, p, x1, y1, x2, y2):
        pen = QPen(self.stroke, 2.4)
        pen.setCapStyle(Qt.RoundCap)
        p.setPen(pen)
        p.drawLine(QPointF(x1, y1), QPointF(x2, y2))
        a = math.atan2(y2 - y1, x2 - x1)
        for da in (2.6, -2.6):
            p.drawLine(QPointF(x2, y2), QPointF(x2 + 5 * math.cos(a + da),
                                                y2 + 5 * math.sin(a + da)))

    def _motion(self, p):
        m = self.motion
        if m == 'up':
            self._arrow(p, 56, 40, 56, 8)
        elif m == 'down':
            self._arrow(p, 56, 8, 56, 40)
        elif m == 'sideways':
            self._arrow(p, 18, 59, 4, 59)
            self._arrow(p, 46, 59, 60, 59)
        elif m == 'still':
            pen = QPen(self.stroke, 1.6, Qt.DashLine)
            p.setPen(pen)
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(QRectF(6, 4, 52, 56))
        elif m == 'around':
            self._arrow(p, 58, 26, 58, 6)
            self._arrow(p, 58, 34, 58, 54)
            self._arrow(p, 14, 59, 3, 59)
        elif m == 'closer':
            self._arrow(p, 50, 14, 60, 4)
            self._arrow(p, 14, 14, 4, 4)
            self._arrow(p, 50, 50, 60, 60)


class GestureGuide(QFrame):
    """Illustrated gesture guide; highlights what the camera sees now."""

    def __init__(self):
        super().__init__()
        self.setObjectName('guide')
        self.setStyleSheet(GUIDE_STYLE)
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 8, 10, 8)
        lay.setSpacing(5)

        head = QHBoxLayout()
        title = QLabel('Gesture guide')
        title.setObjectName('ghead')
        head.addWidget(title)
        self.live = QLabel('Choose "Manual: gestures" to use them.')
        self.live.setObjectName('live')
        head.addWidget(self.live, 1)
        lay.addLayout(head)

        self.rows = {}
        self._section(lay, 'Left hand', 'lefthead',
                      'drives the base (left side of the picture)',
                      LEFT_ROWS)
        self._section(lay, 'Right hand', 'righthead',
                      'moves the arm (right side of the picture)',
                      RIGHT_ROWS)

        safety = QLabel(
            'No hand in view stops the base and freezes the arm. Hold a '
            'new gesture briefly; switching modes never moves the gripper. '
            'Red Stop or Esc stops everything.')
        safety.setObjectName('gsub')
        safety.setWordWrap(True)
        lay.addWidget(safety)

    def _section(self, lay, head, head_style, sub, rows):
        row_lay = QHBoxLayout()
        row_lay.setSpacing(6)
        label = QVBoxLayout()
        h = QLabel(head)
        h.setObjectName(head_style)
        s = QLabel(sub)
        s.setObjectName('gsub')
        s.setWordWrap(True)
        label.addWidget(h)
        label.addWidget(s)
        label.addStretch()
        box = QWidget()
        box.setLayout(label)
        box.setFixedWidth(104)
        row_lay.addWidget(box)
        for key, shape, motion, colors, gesture, action in rows:
            card = QFrame()
            card.setObjectName('grow')
            cl = QVBoxLayout(card)
            cl.setContentsMargins(4, 4, 4, 4)
            cl.setSpacing(1)
            cl.addWidget(HandIcon(shape, motion, colors), 0, Qt.AlignHCenter)
            g = QLabel(gesture)
            g.setObjectName('gesture')
            g.setAlignment(Qt.AlignHCenter)
            a = QLabel(action)
            a.setObjectName('action')
            a.setAlignment(Qt.AlignHCenter)
            cl.addWidget(g)
            cl.addWidget(a)
            row_lay.addWidget(card, 1)
            self.rows[key] = card
        lay.addLayout(row_lay)

    def _highlight(self, on):
        for key, row in self.rows.items():
            state = on.get(key, '')
            if row.property('on') != state:
                row.setProperty('on', state)
                row.style().unpolish(row)
                row.style().polish(row)

    def update_live(self, mode, gs):
        on = {}
        if mode != 'gesture':
            self.live.setText('Choose "Manual: gestures" to use these. '
                              'The webcam view shows what it sees anyway.')
            self._highlight(on)
            return

        left, right = gs.get('left', 'none'), gs.get('right', 'none')
        lin, ang = (gs.get('drive') or [0.0, 0.0])[:2]

        if left == 'fist':
            on['l_fist'] = 'stop'
        elif left == 'open':
            if abs(lin) < 1e-3 and abs(ang) < 1e-3:
                on['l_still'] = 'left'
            if lin > 1e-3:
                on['l_fwd'] = 'left'
            if lin < -1e-3:
                on['l_back'] = 'left'
            if abs(ang) > 1e-3:
                on['l_turn'] = 'left'

        if right == 'fist':
            on['r_fist'] = 'stop'
        elif right == 'pinch':
            on['r_pinch'] = 'right'
            on['r_move'] = 'right'
        elif right == 'open':
            on['r_open'] = 'right'
            on['r_move'] = 'right'
            on['r_reach'] = 'right'

        self._highlight(on)
        if gs.get('camera') not in (None, 'ok'):
            self.live.setText(f'Webcam: {gs["camera"]}')
        else:
            def word(g):
                return {'none': 'not in view', 'other': 'unclear'}.get(g, g)
            self.live.setText(f'Now seeing: left hand {word(left)}, '
                              f'right hand {word(right)}.')


class ControlWindow(QWidget):

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.keys = set()
        self.kb_target = None        # keyboard arm target (yaw, reach, z)
        self.kb_gripper = False
        self.last_mode = None

        self.setWindowTitle('Mobile robot control')
        self.setStyleSheet(STYLE)
        self.setFocusPolicy(Qt.StrongFocus)

        outer = QHBoxLayout(self)
        outer.setContentsMargins(10, 10, 10, 10)
        outer.setSpacing(10)
        root = QVBoxLayout()
        root.setSpacing(7)
        outer.addLayout(root, 1)

        # Header
        head = QHBoxLayout()
        title = QLabel('Mobile robot control')
        f = QFont()
        f.setPointSize(11)
        f.setBold(True)
        title.setFont(f)
        head.addWidget(title)
        head.addStretch()
        self.status = QLabel('Waiting for the robot...')
        head.addWidget(self.status)
        root.addLayout(head)

        # Mode buttons
        modes = QHBoxLayout()
        self.mode_buttons = {}
        for mode in ('auto', 'gesture', 'keyboard'):
            b = QPushButton(MODE_TEXT[mode])
            b.setCheckable(True)
            b.setProperty('mode', True)
            b.setFocusPolicy(Qt.NoFocus)
            b.clicked.connect(lambda _c, m=mode: self.request_mode(m))
            modes.addWidget(b, 1)
            self.mode_buttons[mode] = b
        stop = QPushButton('Stop')
        stop.setObjectName('stop')
        stop.setFocusPolicy(Qt.NoFocus)
        stop.clicked.connect(lambda: self.request_mode('stopped'))
        modes.addWidget(stop)
        root.addLayout(modes)

        # Video
        videos = QHBoxLayout()
        self.webcam = self._video(videos, 'Webcam: hand tracking',
                                  'No webcam image')
        self.camera = self._video(videos, 'Robot camera',
                                  'No camera image')
        root.addLayout(videos)

        # Status panes
        panes = QHBoxLayout()
        self.base = Pane('Base')
        self.base.row('lin', 'Linear')
        self.base.row('ang', 'Angular')
        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(5, 22)
        self.speed.setValue(15)
        self.speed.setFocusPolicy(Qt.NoFocus)
        self.speed.valueChanged.connect(self.speed_changed)
        self.speed_label = QLabel('Max speed 0.15 m/s')
        self.speed_label.setObjectName('caption')
        self.base.grid.addWidget(self.speed_label, 3, 0, 1, 2)
        self.base.grid.addWidget(self.speed, 4, 0, 1, 2)
        panes.addWidget(self.base, 1)

        self.arm = Pane('Arm')
        self.arm.row('ee', 'Gripper at')
        self.arm.row('fingers', 'Fingers')
        self.arm.row('held', 'Cube')
        home = QPushButton('Arm home')
        home.setFocusPolicy(Qt.NoFocus)
        home.clicked.connect(self.arm_home)
        self.arm.grid.addWidget(home, 4, 0, 1, 2)
        panes.addWidget(self.arm, 1)

        self.mission = Pane('Mission')
        self.mission.row('state', 'State')
        self.mission.row('hands', 'Hands')
        hint = QLabel('Automatic resumes from the last safe step.')
        hint.setObjectName('caption')
        hint.setWordWrap(True)
        self.mission.grid.addWidget(hint, 3, 0, 1, 2)
        panes.addWidget(self.mission, 1)
        root.addLayout(panes)

        keys = QLabel(
            'Keyboard mode: W/S drive, A/D turn, I/K arm up/down, '
            'J/L swing, U/O reach, Space gripper, H home, Esc stop')
        keys.setObjectName('caption')
        keys.setWordWrap(True)
        root.addWidget(keys)
        self.guide = GestureGuide()
        root.addWidget(self.guide)
        # Any extra height when the window is enlarged goes to the
        # bottom, not around the video pictures
        root.addStretch(1)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    def _video(self, layout, caption, empty):
        box = QVBoxLayout()
        cap = QLabel(caption)
        cap.setObjectName('caption')
        box.addWidget(cap)
        label = VideoLabel(empty)
        label.setObjectName('video')
        label.setAlignment(Qt.AlignCenter)
        box.addWidget(label)
        layout.addLayout(box, 1)
        return label

    # -----------------------------------------
    # Actions
    # -----------------------------------------

    def request_mode(self, mode):
        self.node.mode_pub.publish(String(data=mode))
        self.setFocus()

    def speed_changed(self, value):
        v = value / 100.0
        self.speed_label.setText(f'Max speed {v:.2f} m/s')
        self.node.speed_pub.publish(Float32(data=v))

    def arm_home(self):
        self.node.home_pub.publish(Empty())
        x, y, z, _ = K.fk(K.HOME)
        self.kb_target = K.xyz_to_polar(x, y, z)

    # -----------------------------------------
    # Keyboard
    # -----------------------------------------

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        key = event.key()
        if key == Qt.Key_Escape:
            self.request_mode('stopped')
        elif key == Qt.Key_Space:
            self.kb_gripper = not self.kb_gripper
        elif key == Qt.Key_H:
            self.arm_home()
        else:
            self.keys.add(key)

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat():
            self.keys.discard(event.key())

    def focusOutEvent(self, event):
        self.keys.clear()            # never keep driving without focus
        super().focusOutEvent(event)

    def _axis(self, plus, minus):
        return (1.0 if plus in self.keys else 0.0) - \
            (1.0 if minus in self.keys else 0.0)

    def keyboard_tick(self, snap):
        dt = 0.05
        cmd = Twist()
        cmd.linear.x = self._axis(Qt.Key_W, Qt.Key_S) or \
            self._axis(Qt.Key_Up, Qt.Key_Down)
        cmd.angular.z = self._axis(Qt.Key_A, Qt.Key_D) or \
            self._axis(Qt.Key_Left, Qt.Key_Right)
        self.node.cmd_pub.publish(cmd)

        if self.kb_target is None:
            if snap['joints'] is None:
                return
            x, y, z, _ = K.fk(snap['joints'])
            self.kb_target = K.xyz_to_polar(x, y, z)
        yaw, reach, z = self.kb_target
        yaw += 0.6 * dt * self._axis(Qt.Key_J, Qt.Key_L)
        z += 0.08 * dt * self._axis(Qt.Key_I, Qt.Key_K)
        reach += 0.08 * dt * self._axis(Qt.Key_O, Qt.Key_U)
        self.kb_target = K.clamp_polar(yaw, reach, z)

        msg = PointStamped()
        msg.header.frame_id = 'base_footprint'
        msg.point.x, msg.point.y, msg.point.z = K.polar_to_xyz(
            *self.kb_target)
        self.node.target_pub.publish(msg)
        self.node.gripper_pub.publish(Bool(data=self.kb_gripper))

    # -----------------------------------------
    # Refresh
    # -----------------------------------------

    def tick(self):
        snap = self.node.snapshot()
        mode = snap['mode']

        if mode != self.last_mode:
            if mode == 'keyboard':
                self.kb_target = None        # start from where the arm is
                self.keys.clear()
            self.last_mode = mode
        for m, b in self.mode_buttons.items():
            b.setChecked(m == mode)

        if mode is None:
            self.status.setText('Waiting for the control mux...')
        else:
            self.status.setText(f'Mode: {MODE_TEXT.get(mode, mode)}')

        if mode == 'keyboard':
            self.keyboard_tick(snap)

        for label, msg in ((self.webcam, snap['webcam']),
                           (self.camera, snap['camera'])):
            pm = to_pixmap(msg, label.width() - 4, label.height() - 4)
            if pm is not None:
                label.setPixmap(pm)

        lin, ang = snap['wheels']
        self.base.set('lin', f'{lin:+.2f} m/s')
        self.base.set('ang', f'{ang:+.2f} rad/s')
        if snap['max_speed'] is not None and not self.speed.isSliderDown():
            v = int(round(snap['max_speed'] * 100))
            if v != self.speed.value():
                self.speed.blockSignals(True)
                self.speed.setValue(v)
                self.speed.blockSignals(False)
                self.speed_label.setText(
                    f'Max speed {snap["max_speed"]:.2f} m/s')

        if snap['joints'] is not None:
            x, y, z, p = K.fk(snap['joints'])
            self.arm.set('ee', f'({x:.2f}, {y:+.2f}, {z:.2f}) m')
        if snap['gripper'] is not None:
            g = snap['gripper']
            self.arm.set('fingers', 'open' if g > 0.015 else
                         f'closed ({g * 2000:.0f} mm gap)')
        self.arm.set('held', 'in gripper' if snap['held'] else 'not held')

        self.mission.set('state', snap['mission'])
        gs = snap['gesture']
        self.guide.update_live(mode, gs)
        if gs.get('camera') not in (None, 'ok'):
            self.mission.set('hands', f'webcam {gs["camera"]}')
        elif gs:
            self.mission.set(
                'hands', f'L {gs.get("left", "-")}, R {gs.get("right", "-")}'
                f' ({gs.get("fps", 0):.0f} fps)')


def main(args=None):
    rclpy.init(args=args)
    node = GuiNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    app = QApplication(sys.argv)
    win = ControlWindow(node)
    # Start at about two thirds of the screen; the window can be made
    # smaller (the videos shrink) or larger
    # Widest window (up to two thirds of the screen) whose contents fit
    # in 88 % of the screen height
    avail = app.primaryScreen().availableGeometry()
    width = min(1200, int(avail.width() * 0.66))
    min_w = win.minimumSizeHint().width()
    while (width > min_w
           and win.layout().totalHeightForWidth(width)
           > avail.height() * 0.88):
        width -= 20
    height = win.layout().totalHeightForWidth(width)
    if height <= 0:
        height = win.sizeHint().height()
    win.resize(width, min(height, avail.height()))
    win.show()
    win.setFocus()
    code = app.exec()

    # Closing the window never leaves the robot under keyboard control
    node.cmd_pub.publish(Twist())
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
