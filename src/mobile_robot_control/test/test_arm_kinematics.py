# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0

import itertools
import math

from mobile_robot_control import arm_kinematics as K


def test_ik_fk_round_trip():
    for x, y, z, p in [(0.20, 0.0, 0.21, 0.0), (0.15, 0.08, 0.30, 0.2),
                       (0.10, -0.10, 0.12, -0.4)]:
        q = K.ik(x, y, z, p)
        assert q is not None
        fx, fy, fz, fp = K.fk(q)
        assert math.isclose(fx, x, abs_tol=1e-9)
        assert math.isclose(fy, y, abs_tol=1e-9)
        assert math.isclose(fz, z, abs_tol=1e-9)
        assert math.isclose(fp, p, abs_tol=1e-9)


def test_home_pose_is_horizontal():
    assert math.isclose(K.fk(K.HOME)[3], 0.0, abs_tol=1e-9)


def test_unreachable_returns_none():
    assert K.ik(1.0, 0.0, 0.2) is None


def test_manual_workspace_is_reachable():
    """Every corner and edge point of the manual-control workspace has
    an IK solution with some gripper pitch."""
    yaws = [-K.YAW_LIMIT, 0.0, K.YAW_LIMIT]
    reaches = [K.REACH_MIN, (K.REACH_MIN + K.REACH_MAX) / 2, K.REACH_MAX]
    zs = [K.Z_MIN, (K.Z_MIN + K.Z_MAX) / 2, K.Z_MAX]
    for yaw, reach, z in itertools.product(yaws, reaches, zs):
        q, _ = K.ik_any_pitch(*K.polar_to_xyz(yaw, reach, z))
        assert q is not None, (yaw, reach, z)


def test_clamp_and_polar_round_trip():
    yaw, reach, z = K.clamp_polar(5.0, 1.0, -1.0)
    assert (yaw, reach, z) == (K.YAW_LIMIT, K.REACH_MAX, K.Z_MIN)
    p = K.xyz_to_polar(*K.polar_to_xyz(0.3, 0.2, 0.15))
    assert all(math.isclose(a, b) for a, b in zip(p, (0.3, 0.2, 0.15)))
