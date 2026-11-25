# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Hand-gesture interpretation, independent of the camera and of ROS.

Input is the 21 MediaPipe hand landmarks as (x, y) in normalized image
coordinates of the mirrored webcam image (x to the right, y down, both
0..1), so the image behaves like a mirror. The image is split in two:

  left half   drives the base like a joystick
  right half  moves the arm (side to side = swing, up/down = height,
              closer to the camera = reach further)

Gestures: open hand (active), fist (stop / freeze), pinch of thumb and
index finger (close the gripper).
"""

import json
import math
import statistics

from mobile_robot_control import arm_kinematics as K

WRIST = 0
THUMB_TIP = 4
INDEX_TIP, INDEX_PIP = 8, 6
MIDDLE_MCP = 9
FINGERS = [(8, 6), (12, 10), (16, 14), (20, 18)]   # (tip, pip)

OPEN, FIST, PINCH, OTHER = 'open', 'fist', 'pinch', 'other'

PINCH_RATIO = 0.30      # thumb-index tip distance / hand size

# Drive joystick: centre and half-ranges in the left half of the image
DRIVE_CENTER = (0.25, 0.55)
DRIVE_RANGE = (0.17, 0.25)
DEAD_ZONE = 0.22         # of the joystick range

# Arm mapping in the right half of the image
ARM_X = (0.55, 0.95)     # image x -> yaw +limit .. -limit
ARM_Y = (0.15, 0.85)     # image y -> z max .. min
HAND_SIZE = (0.09, 0.17)  # wrist-to-knuckle length: far .. near


class Config:
    """Per-user tuning: where the hands rest (from calibration) and how
    far they must move (sensitivity: 1 = default, 2 = half the
    movement). The defaults reproduce the module constants above."""

    def __init__(self, drive_center=DRIVE_CENTER, arm_center=(0.75, 0.50),
                 hand_size=0.13, sensitivity=1.0):
        self.drive_center = tuple(drive_center)
        self.arm_center = tuple(arm_center)
        self.hand_size = float(hand_size)
        self.sensitivity = round(max(0.5, min(2.5, float(sensitivity))), 2)

    @property
    def drive_range(self):
        return (DRIVE_RANGE[0] / self.sensitivity,
                DRIVE_RANGE[1] / self.sensitivity)

    @property
    def arm_x(self):
        h = 0.20 / self.sensitivity
        return (self.arm_center[0] - h, self.arm_center[0] + h)

    @property
    def arm_y(self):
        h = 0.35 / self.sensitivity
        return (self.arm_center[1] - h, self.arm_center[1] + h)

    @property
    def hand_range(self):
        f = 0.31 / self.sensitivity
        return (self.hand_size * (1 - f), self.hand_size * (1 + f))

    def to_json(self):
        return json.dumps({
            'drive_center': self.drive_center,
            'arm_center': self.arm_center,
            'hand_size': self.hand_size,
            'sensitivity': self.sensitivity,
        })

    @classmethod
    def from_json(cls, text):
        d = json.loads(text)
        return cls(d['drive_center'], d['arm_center'], d['hand_size'],
                   d.get('sensitivity', 1.0))


DEFAULT = Config()


def calibrate(left_hands, right_hands, sensitivity=1.0):
    """Config centred on where the user held their open hands (lists of
    landmark sets collected over a few seconds). Either list may be
    empty; that part keeps its default."""

    def median_point(hands):
        return (statistics.median(palm(h)[0] for h in hands),
                statistics.median(palm(h)[1] for h in hands))

    drive = DEFAULT.drive_center
    if left_hands:
        x, y = median_point(left_hands)
        drive = (max(0.10, min(0.40, x)), max(0.25, min(0.80, y)))
    arm, size = DEFAULT.arm_center, DEFAULT.hand_size
    if right_hands:
        x, y = median_point(right_hands)
        arm = (max(0.62, min(0.88, x)), max(0.25, min(0.75, y)))
        size = max(0.05, min(0.30, statistics.median(
            hand_size(h) for h in right_hands)))
    return Config(drive, arm, size, sensitivity)


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def hand_size(lm):
    return _dist(lm[WRIST], lm[MIDDLE_MCP])


def palm(lm):
    return lm[MIDDLE_MCP]


def extended_fingers(lm):
    w = lm[WRIST]
    return sum(
        1 for tip, pip in FINGERS
        if _dist(w, lm[tip]) > 1.1 * _dist(w, lm[pip])
    )


def classify(lm):
    size = hand_size(lm)
    if size <= 1e-6:
        return OTHER
    if _dist(lm[THUMB_TIP], lm[INDEX_TIP]) / size < PINCH_RATIO:
        return PINCH
    n = extended_fingers(lm)
    if n >= 4:
        return OPEN
    if n <= 1:
        return FIST
    return OTHER


def side(lm):
    return 'left' if palm(lm)[0] < 0.5 else 'right'


def _lerp_clamped(v, v0, v1, out0, out1):
    f = (v - v0) / (v1 - v0)
    f = max(0.0, min(1.0, f))
    return out0 + f * (out1 - out0)


def drive_command(lm, cfg=DEFAULT):
    """(linear, angular) in -1..1 from a left-half hand. Only an open
    hand drives; anything else (fist, pinch, unclear) means stop."""

    if classify(lm) != OPEN:
        return 0.0, 0.0

    px, py = palm(lm)
    rx, ry = cfg.drive_range
    jx = (px - cfg.drive_center[0]) / rx
    jy = (cfg.drive_center[1] - py) / ry
    jx = max(-1.0, min(1.0, jx))
    jy = max(-1.0, min(1.0, jy))

    mag = math.hypot(jx, jy)
    if mag < DEAD_ZONE:
        return 0.0, 0.0

    # Rescale so the speed starts from zero at the dead-zone edge
    scale = min(1.0, (mag - DEAD_ZONE) / (1.0 - DEAD_ZONE)) / mag
    linear = jy * scale
    angular = -jx * scale       # hand to the right = turn right
    return linear, angular


def arm_target(lm, cfg=DEFAULT):
    """(x, y, z) end-effector target in base_footprint from a
    right-half hand, inside the manual workspace."""

    px, py = palm(lm)
    ax, ay, hs = cfg.arm_x, cfg.arm_y, cfg.hand_range
    yaw = _lerp_clamped(px, ax[0], ax[1], K.YAW_LIMIT, -K.YAW_LIMIT)
    z = _lerp_clamped(py, ay[0], ay[1], K.Z_MAX, K.Z_MIN)
    reach = _lerp_clamped(hand_size(lm), hs[0], hs[1],
                          K.REACH_MIN, K.REACH_MAX)
    return K.polar_to_xyz(*K.clamp_polar(yaw, reach, z))
