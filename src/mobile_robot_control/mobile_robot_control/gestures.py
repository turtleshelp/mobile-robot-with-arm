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

import math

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


def drive_command(lm):
    """(linear, angular) in -1..1 from a left-half hand. Only an open
    hand drives; anything else (fist, pinch, unclear) means stop."""

    if classify(lm) != OPEN:
        return 0.0, 0.0

    px, py = palm(lm)
    jx = (px - DRIVE_CENTER[0]) / DRIVE_RANGE[0]
    jy = (DRIVE_CENTER[1] - py) / DRIVE_RANGE[1]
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


def arm_target(lm):
    """(x, y, z) end-effector target in base_footprint from a
    right-half hand, inside the manual workspace."""

    px, py = palm(lm)
    yaw = _lerp_clamped(px, ARM_X[0], ARM_X[1], K.YAW_LIMIT, -K.YAW_LIMIT)
    z = _lerp_clamped(py, ARM_Y[0], ARM_Y[1], K.Z_MAX, K.Z_MIN)
    reach = _lerp_clamped(hand_size(lm), HAND_SIZE[0], HAND_SIZE[1],
                          K.REACH_MIN, K.REACH_MAX)
    return K.polar_to_xyz(*K.clamp_polar(yaw, reach, z))
