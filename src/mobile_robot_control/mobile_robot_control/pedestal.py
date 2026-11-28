# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Is there a pedestal in front of the robot, and is the gripper over it?

Pedestal detection is the mission's docking method (fit a line to the
nearest LiDAR points in front, see measure_table_edge in
mobile_manipulation_mission.py), as a pure function. All positions are in
base_footprint (x forward, y left).
"""

import math

PEDESTAL_SIZE = 0.25      # m, square
PEDESTAL_TOP = 0.18       # m
CUBE_SIZE = 0.04
GRASP_HIGH = 0.005        # end effector above the cube centre (mission)
SCAN_OFFSET_X = -0.024    # base_scan in base_footprint (URDF)


def find_pedestal(ranges, angle_min, angle_increment, range_min, range_max,
                  scan_offset_x=SCAN_OFFSET_X):
    """(distance, yaw_error, lateral, width) of a pedestal face in front
    of the robot, or None if none is seen (or what is seen is not
    pedestal-sized, e.g. a wall)."""

    xs, ys = [], []
    for i, r in enumerate(ranges):
        if not (range_min < r < range_max):
            continue
        a = angle_min + i * angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        if abs(a) > math.radians(60):
            continue
        x = r * math.cos(a) + scan_offset_x
        y = r * math.sin(a)
        if 0.05 < x < 1.05 and abs(y) < 0.45:
            xs.append(x)
            ys.append(y)
    if len(xs) < 8:
        return None

    x_near = min(xs)
    pts = [(x, y) for x, y in zip(xs, ys) if x < x_near + 0.07]
    if len(pts) < 5:
        return None

    n = len(pts)
    my = sum(p[1] for p in pts) / n
    mx = sum(p[0] for p in pts) / n
    syy = sum((p[1] - my) ** 2 for p in pts)
    if syy < 1e-6:
        return None
    b = sum((p[1] - my) * (p[0] - mx) for p in pts) / syy
    a = mx - b * my

    yaw_error = -math.atan(b)
    distance = a * math.cos(math.atan(b))
    y_vals = [p[1] for p in pts]
    lateral = (min(y_vals) + max(y_vals)) / 2.0
    width = max(y_vals) - min(y_vals)

    if abs(width - PEDESTAL_SIZE) > 0.09:
        return None
    return distance, yaw_error, lateral, width


def gripper_over_pedestal(ee, pedestal):
    """(ok, reason): would a cube held at end effector position ee land
    on the pedestal top if released now?"""

    if pedestal is None:
        return False, 'no pedestal in front of the robot'
    distance, yaw_error, lateral, _w = pedestal
    x, y, z = ee

    # End effector in the pedestal face's frame (depth behind the front
    # face, side offset from its centre)
    c, s = math.cos(yaw_error), math.sin(yaw_error)
    fx = distance * c
    fy = lateral
    depth = (x - fx) * c - (y - fy) * s
    side = (x - fx) * s + (y - fy) * c

    cube_centre_depth = depth + 0.008          # grasp_short ahead of the EE
    margin = CUBE_SIZE / 2.0
    if not (margin <= cube_centre_depth <= PEDESTAL_SIZE - margin):
        return False, 'gripper not over the pedestal top'
    if abs(side) > PEDESTAL_SIZE / 2.0 - margin:
        return False, 'gripper beside the pedestal'

    cube_bottom = z - GRASP_HIGH - CUBE_SIZE / 2.0
    if cube_bottom < PEDESTAL_TOP - 0.01:
        return False, 'cube below the pedestal top'
    if cube_bottom > PEDESTAL_TOP + 0.06:
        return False, 'cube too high above the pedestal (lower it first)'
    return True, 'over the pedestal'
