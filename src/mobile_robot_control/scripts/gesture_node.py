#!/usr/bin/env python3
# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Hand-gesture teleoperation from a webcam (MediaPipe Hands).

The mirrored webcam image is split in two halves:

  left hand  (left half)   drives the base like a joystick; only an open
                           hand drives, a fist or no hand is a stop
  right hand (right half)  moves the arm: side to side swings it, up and
                           down sets the height, moving the hand closer
                           to the camera reaches further; pinching thumb
                           and index finger closes the gripper, an open
                           hand opens it, a fist freezes the arm

Commands are always published; the control mux and arm teleop node only
use them in the gesture control mode. See mobile_robot_control/gestures.py
for the mapping.

Topics
  out  /teleop/gesture/cmd_vel      geometry_msgs/Twist (normalized -1..1)
  out  /teleop/gesture/arm_target   geometry_msgs/PointStamped
  out  /teleop/gesture/gripper      std_msgs/Bool (true = close)
  out  /gesture/image               sensor_msgs/Image (annotated preview)
  out  /gesture/state               std_msgs/String (JSON summary)
"""

import json
import os
import threading
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped, Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, Float32, String

from mobile_robot_control import gestures as G

TEAL = (29, 158, 117)        # RGB, left hand (drive)
PURPLE = (127, 119, 221)     # RGB, right hand (arm)
CORAL = (216, 90, 48)
WHITE = (240, 240, 235)
GRAY = (136, 135, 128)

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
    (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17),
]


class GestureNode(Node):

    def __init__(self):
        super().__init__('gesture_node')

        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('preview_width', 480)
        self.declare_parameter('preview_rate', 15.0)
        self.declare_parameter('smoothing', 0.35)   # 0..1, higher = faster
        # Calibration and sensitivity are kept here between runs
        self.declare_parameter('settings_file',
                               '/ws/.gesture_settings.json')

        self.device = self.get_parameter('device').value
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.preview_width = self.get_parameter('preview_width').value
        self.preview_period = 1.0 / self.get_parameter('preview_rate').value
        self.alpha = self.get_parameter('smoothing').value
        self.settings_file = self.get_parameter('settings_file').value
        self.cfg = self._load_settings()
        self.calib_until = None      # collecting calibration samples
        self.calib_left, self.calib_right = [], []
        self.calib_note = ''
        self.create_subscription(Empty, '/gesture/calibrate',
                                 self._calibrate_cb, 10)
        self.create_subscription(Float32, '/gesture/sensitivity',
                                 self._sensitivity_cb, 10)

        self.cmd_pub = self.create_publisher(
            Twist, '/teleop/gesture/cmd_vel', 10)
        self.target_pub = self.create_publisher(
            PointStamped, '/teleop/gesture/arm_target', 10)
        self.gripper_pub = self.create_publisher(
            Bool, '/teleop/gesture/gripper', 10)
        self.image_pub = self.create_publisher(Image, '/gesture/image', 2)
        self.state_pub = self.create_publisher(String, '/gesture/state', 10)

        self.arm_smoothed = None
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    # -----------------------------------------
    # Calibration and sensitivity
    # -----------------------------------------

    def _load_settings(self):
        try:
            with open(self.settings_file) as f:
                cfg = G.Config.from_json(f.read())
            self.get_logger().info(f'Gesture settings from '
                                   f'{self.settings_file}')
            return cfg
        except (OSError, ValueError, KeyError):
            return G.Config()

    def _save_settings(self):
        try:
            tmp = self.settings_file + '.tmp'
            with open(tmp, 'w') as f:
                f.write(self.cfg.to_json())
            os.replace(tmp, self.settings_file)
        except OSError as e:
            self.get_logger().warn(f'Could not save gesture settings: {e}')

    def _calibrate_cb(self, _msg):
        self.calib_left, self.calib_right = [], []
        self.calib_until = time.monotonic() + 3.0
        self.calib_note = 'hold both hands open, relaxed and still'
        self.get_logger().info('Gesture calibration: collecting for 3 s')

    def _sensitivity_cb(self, msg):
        c = self.cfg
        self.cfg = G.Config(c.drive_center, c.arm_center, c.hand_size,
                            msg.data)
        self._save_settings()

    def _calibration_step(self, hands):
        if self.calib_until is None:
            return
        for side, store in (('left', self.calib_left),
                            ('right', self.calib_right)):
            lm = hands.get(side)
            if lm is not None and G.classify(lm) == G.OPEN:
                store.append(lm)
        if time.monotonic() < self.calib_until:
            return
        self.calib_until = None
        if len(self.calib_left) < 10 and len(self.calib_right) < 10:
            self.calib_note = ('calibration failed: no open hands seen; '
                               'try again')
            return
        self.cfg = G.calibrate(
            self.calib_left if len(self.calib_left) >= 10 else [],
            self.calib_right if len(self.calib_right) >= 10 else [],
            self.cfg.sensitivity)
        self._save_settings()
        parts = [name for name, l in (('left', self.calib_left),
                                      ('right', self.calib_right))
                 if len(l) >= 10]
        self.calib_note = f'calibrated ({" and ".join(parts)} hand)'
        self.get_logger().info(f'Gesture calibration: {self.cfg.to_json()}')

    # -----------------------------------------

    def _open_camera(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, 30)
        return cap

    def _loop(self):
        import mediapipe as mp   # heavy import, keep it off the main thread

        hands = mp.solutions.hands.Hands(
            static_image_mode=False,
            max_num_hands=2,
            model_complexity=0,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.5,
        )

        cap = None
        last_preview = 0.0
        fps = 0.0
        last = time.monotonic()

        while self.running and rclpy.ok():
            if cap is None:
                cap = self._open_camera()
                if cap is None:
                    self._publish_state({'camera': 'not found',
                                         'device': self.device})
                    self.cmd_pub.publish(Twist())
                    self.get_logger().error(
                        f'Cannot open camera {self.device}; retrying',
                        throttle_duration_sec=10.0)
                    time.sleep(2.0)
                    continue
                self.get_logger().info(f'Camera {self.device} opened')

            ok, frame = cap.read()
            if not ok:
                self.get_logger().warn('Camera read failed; reopening')
                cap.release()
                cap = None
                self.cmd_pub.publish(Twist())
                continue

            frame = cv2.flip(frame, 1)                       # mirror
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb.flags.writeable = False
            result = hands.process(rgb)
            rgb.flags.writeable = True

            hands_by_side = self._hands_by_side(result)
            self._calibration_step(hands_by_side)
            state = self._act(hands_by_side)
            if self.calib_until is not None:
                left = max(0.0, self.calib_until - time.monotonic())
                state['calib'] = f'calibrating, {left:.0f} s: ' \
                    + self.calib_note
            elif self.calib_note:
                state['calib'] = self.calib_note
            state['sensitivity'] = round(self.cfg.sensitivity, 2)

            now = time.monotonic()
            fps = 0.9 * fps + 0.1 / max(1e-3, now - last)
            last = now
            state['fps'] = round(fps, 1)
            state['camera'] = 'ok'
            self._publish_state(state)

            if now - last_preview >= self.preview_period:
                last_preview = now
                self._publish_preview(rgb, hands_by_side, state)

        if cap is not None:
            cap.release()
        hands.close()

    @staticmethod
    def _hands_by_side(result):
        """{'left': landmarks, 'right': landmarks}; if two hands are on
        the same side, the larger (closer) one wins."""
        found = {}
        for hand in result.multi_hand_landmarks or []:
            lm = [(p.x, p.y) for p in hand.landmark]
            s = G.side(lm)
            if s not in found or G.hand_size(lm) > G.hand_size(found[s]):
                found[s] = lm
        return found

    def _act(self, hands):
        state = {}

        # Base: dead man, so no (open) left hand = stop. Nothing moves
        # while calibrating.
        calibrating = self.calib_until is not None
        left = hands.get('left')
        lin = ang = 0.0
        if left is not None:
            state['left'] = G.classify(left)
            if not calibrating:
                lin, ang = G.drive_command(left, self.cfg)
        else:
            state['left'] = 'none'
        cmd = Twist()
        cmd.linear.x = float(lin)
        cmd.angular.z = float(ang)
        self.cmd_pub.publish(cmd)
        state['drive'] = [round(lin, 2), round(ang, 2)]

        # Arm: open or pinch moves it, a fist (or no hand) freezes it
        right = hands.get('right')
        if right is None:
            state['right'] = 'none'
            self.arm_smoothed = None
            return state
        g = G.classify(right)
        state['right'] = g
        if g not in (G.OPEN, G.PINCH) or calibrating:
            self.arm_smoothed = None
            return state

        target = G.arm_target(right, self.cfg)
        if self.arm_smoothed is None:
            self.arm_smoothed = target
        else:
            a = self.alpha
            self.arm_smoothed = tuple(
                a * t + (1 - a) * s
                for t, s in zip(target, self.arm_smoothed))

        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.point.x, msg.point.y, msg.point.z = (
            float(v) for v in self.arm_smoothed)
        self.target_pub.publish(msg)
        self.gripper_pub.publish(Bool(data=(g == G.PINCH)))
        state['arm_target'] = [round(v, 3) for v in self.arm_smoothed]
        state['gripper'] = 'close' if g == G.PINCH else 'open'
        return state

    def _publish_state(self, state):
        self.state_pub.publish(String(data=json.dumps(state)))

    # -----------------------------------------
    # Preview image
    # -----------------------------------------

    def _publish_preview(self, rgb, hands, state):
        h, w = rgb.shape[:2]
        scale = self.preview_width / float(w)
        img = cv2.resize(rgb, (self.preview_width, int(h * scale)))
        img = (img * 0.75).astype(np.uint8)          # dim for contrast
        ih, iw = img.shape[:2]

        def px(p):
            return int(p[0] * iw), int(p[1] * ih)

        cv2.line(img, (iw // 2, 0), (iw // 2, ih), GRAY, 1)
        cx, cy = px(self.cfg.drive_center)
        rx = int(G.DEAD_ZONE * self.cfg.drive_range[0] * iw)
        ry = int(G.DEAD_ZONE * self.cfg.drive_range[1] * ih)
        cv2.ellipse(img, (cx, cy), (rx, ry), 0, 0, 360, GRAY, 1)

        for s, color in (('left', TEAL), ('right', PURPLE)):
            lm = hands.get(s)
            if lm is None:
                continue
            gesture = G.classify(lm)
            c = CORAL if gesture == G.FIST else color
            for a, b in HAND_CONNECTIONS:
                cv2.line(img, px(lm[a]), px(lm[b]), c, 2)
            for p in lm:
                cv2.circle(img, px(p), 3, c, -1)
            if s == 'left':
                cv2.line(img, (cx, cy), px(G.palm(lm)), c, 2)
            x0, y0 = px(lm[G.WRIST])
            cv2.putText(img, gesture, (x0 - 20, min(ih - 8, y0 + 22)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)

        lin, ang = state.get('drive', (0.0, 0.0))
        cv2.putText(img, f'drive {lin:+.2f} {ang:+.2f}', (8, ih - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1, cv2.LINE_AA)
        cv2.putText(img, f'gripper {state.get("gripper", "-")}',
                    (iw // 2 + 8, ih - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, WHITE, 1, cv2.LINE_AA)

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'webcam'
        msg.height, msg.width = ih, iw
        msg.encoding = 'rgb8'
        msg.step = iw * 3
        msg.data = np.ascontiguousarray(img).tobytes()
        self.image_pub.publish(msg)

    def stop(self):
        self.running = False
        self.thread.join(timeout=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = GestureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
