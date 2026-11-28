# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0

import math

from mobile_robot_control import pedestal as P

N = 360
INC = 2 * math.pi / N


def scan_of_face(distance, width, lateral=0.0, far=3.0):
    """LiDAR ranges (base_scan at the origin, 1 deg steps) seeing a flat
    face `distance` m ahead spanning `width` m, centred at `lateral`."""
    ranges = [far] * N
    d = distance - P.SCAN_OFFSET_X
    for i in range(N):
        a = math.atan2(math.sin(i * INC), math.cos(i * INC))
        if abs(a) >= math.pi / 2:
            continue
        y = d * math.tan(a)
        if abs(y - lateral) <= width / 2:
            ranges[i] = d / math.cos(a)
    return ranges


def ped(distance=0.17, lateral=0.0):
    return P.find_pedestal(scan_of_face(distance, 0.25, lateral), 0.0, INC,
                           0.12, 3.5)


def test_finds_a_pedestal():
    p = ped(0.40, 0.03)
    assert p is not None
    dist, yaw, lat, width = p
    assert abs(dist - 0.40) < 0.01 and abs(yaw) < 0.02
    assert abs(lat - 0.03) < 0.03 and abs(width - 0.25) < 0.05


def test_a_wall_is_not_a_pedestal():
    wall = scan_of_face(0.40, 2.0)
    assert P.find_pedestal(wall, 0.0, INC, 0.12, 3.5) is None


def test_nothing_in_front():
    assert P.find_pedestal([3.0] * N, 0.0, INC, 0.12, 3.5) is None


def test_mission_place_pose_is_over_the_pedestal():
    # The mission releases with the EE 0.022 m behind the face and the
    # cube bottom 3 mm above the top (place_cube)
    p = ped(0.17)
    ee = (0.17 + 0.022, 0.0, P.PEDESTAL_TOP + 0.02 + 0.003 + P.GRASP_HIGH)
    ok, why = P.gripper_over_pedestal(ee, p)
    assert ok, why


def test_release_refused_in_front_of_or_beside_or_high_above():
    p = ped(0.17)
    z = P.PEDESTAL_TOP + 0.03
    assert not P.gripper_over_pedestal((0.12, 0.0, z), p)[0]      # in front
    assert not P.gripper_over_pedestal((0.20, 0.14, z), p)[0]     # beside
    assert not P.gripper_over_pedestal((0.20, 0.0, 0.33), p)[0]   # too high
    assert not P.gripper_over_pedestal((0.20, 0.0, z), None)[0]   # no ped.
