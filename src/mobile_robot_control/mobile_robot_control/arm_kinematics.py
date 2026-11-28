# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Analytic kinematics of the OpenMANIPULATOR-X on the mobile base.

All positions are of end_effector_link in base_footprint (x forward,
z up). The arm is a yaw joint (joint1) followed by a planar 3-link chain
(joints 2-4); pitch is the gripper angle (0 = horizontal, positive =
tilted up). Geometry is from the URDF.
"""

import math

J1_X = -0.080                       # joint1 (yaw) axis
SH_Z = 0.1775                       # joint2 (shoulder) height
LINK_A = math.hypot(0.024, 0.128)
LINK_A_ANGLE = math.atan2(0.128, 0.024)
LINK_B = 0.124
EE_LEN = 0.126                      # link5 -> end_effector_link
TIP_LEN = 0.021                     # end_effector_link -> fingertips

JOINT_LIMITS = [
    (-2.82, 2.82),
    (-1.79, 1.57),
    (-0.94, 1.38),
    (-1.79, 2.04),
]

HOME = [0.0, -1.0, 0.7, 0.3]        # MoveIt SRDF home pose


def ik(x, y, z, pitch=0.0):
    """Joint angles that put end_effector_link at (x, y, z) with the
    given gripper pitch. Elbow-up solution. None if unreachable or
    outside the joint limits."""

    q1 = math.atan2(y, x - J1_X)
    r = math.hypot(x - J1_X, y)

    wx = r - EE_LEN * math.cos(pitch)
    wz = (z - SH_Z) - EE_LEN * math.sin(pitch)

    a = LINK_A
    b = LINK_B
    c = (wx * wx + wz * wz - a * a - b * b) / (2.0 * a * b)

    if abs(c) > 1.0:
        return None

    delta = math.acos(c)
    t1 = math.atan2(wz, wx) + math.atan2(
        b * math.sin(delta), a + b * math.cos(delta)
    )
    t2 = t1 - delta

    q2 = LINK_A_ANGLE - t1
    q3 = -t2 - q2
    q4 = -pitch + t2

    q = [q1, q2, q3, q4]

    for v, (lo, hi) in zip(q, JOINT_LIMITS):
        if not (lo <= v <= hi):
            return None

    return q


def fk(q):
    """(x, y, z, pitch) of end_effector_link for joint angles q."""

    q1, q2, q3, q4 = q
    t1 = LINK_A_ANGLE - q2
    t2 = -(q2 + q3)
    t3 = -(q2 + q3 + q4)
    r = (LINK_A * math.cos(t1) + LINK_B * math.cos(t2)
         + EE_LEN * math.cos(t3))
    z = (LINK_A * math.sin(t1) + LINK_B * math.sin(t2)
         + EE_LEN * math.sin(t3))
    return (J1_X + r * math.cos(q1), r * math.sin(q1), SH_Z + z, t3)


def fingertip(q):
    """Fingertip x and end-effector z in base_footprint."""

    x, y, z, pitch = fk(q)
    q1 = q[0]
    return x + TIP_LEN * math.cos(pitch) * math.cos(q1), z


def ik_any_pitch(x, y, z, preferred=0.0,
                 pitches=(0.0, -0.2, 0.2, -0.4, 0.4, -0.6, 0.6, -0.8)):
    """IK that tries the preferred pitch first, then nearby ones, so a
    target just outside the horizontal-gripper workspace is still
    reached with the gripper tilted. Returns (q, pitch) or (None, None)."""

    for p in sorted(pitches, key=lambda p: abs(p - preferred)):
        q = ik(x, y, z, p)
        if q is not None:
            return q, p
    return None, None


# Workspace for manual control, as yaw around joint1, horizontal reach
# from the joint1 axis and height. Chosen so every point is reachable
# with some gripper pitch and the gripper stays clear of the robot body
# and the lidar behind the arm.
YAW_LIMIT = 1.3
REACH_MIN = 0.14
REACH_MAX = 0.32
Z_MIN = 0.08
Z_MAX = 0.36


def clamp_polar(yaw, reach, z):
    return (
        max(-YAW_LIMIT, min(YAW_LIMIT, yaw)),
        max(REACH_MIN, min(REACH_MAX, reach)),
        max(Z_MIN, min(Z_MAX, z)),
    )


def polar_to_xyz(yaw, reach, z):
    return (J1_X + reach * math.cos(yaw), reach * math.sin(yaw), z)


def xyz_to_polar(x, y, z):
    return (math.atan2(y, x - J1_X), math.hypot(x - J1_X, y), z)
