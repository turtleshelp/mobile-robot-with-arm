# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0

import math

from mobile_robot_control import arm_kinematics as K
from mobile_robot_control import gestures as G


def make_hand(cx, cy, size=0.12, pose='open'):
    """Synthetic upright hand: knuckles (landmark 9) at (cx, cy), wrist
    `size` below them."""
    lm = [(cx, cy)] * 21
    lm = list(lm)
    wrist = (cx, cy + size)
    lm[0] = wrist
    lm[9] = (cx, cy)
    xs = [-0.3, -0.1, 0.1, 0.3]
    for (tip, pip), dx in zip(G.FINGERS, xs):
        lm[pip] = (cx + dx * size, cy - 0.4 * size)
        if pose == 'fist':
            lm[tip] = (cx + dx * size, cy + 0.3 * size)
        else:
            lm[tip] = (cx + dx * size, cy - 1.0 * size)
    lm[4] = (cx - 0.6 * size, cy + 0.1 * size)       # thumb out
    if pose == 'pinch':
        lm[8] = (cx - 0.45 * size, cy)
        lm[4] = (cx - 0.5 * size, cy + 0.02 * size)
    return lm


def test_classify():
    assert G.classify(make_hand(0.3, 0.5)) == G.OPEN
    assert G.classify(make_hand(0.3, 0.5, pose='fist')) == G.FIST
    assert G.classify(make_hand(0.3, 0.5, pose='pinch')) == G.PINCH


def test_side():
    assert G.side(make_hand(0.2, 0.5)) == 'left'
    assert G.side(make_hand(0.8, 0.5)) == 'right'


def test_drive_dead_zone_and_directions():
    cx, cy = G.DRIVE_CENTER
    assert G.drive_command(make_hand(cx, cy)) == (0.0, 0.0)

    lin, ang = G.drive_command(make_hand(cx, cy - 0.2))     # hand up
    assert lin > 0.5 and abs(ang) < 1e-9

    lin, ang = G.drive_command(make_hand(cx, cy + 0.2))     # hand down
    assert lin < -0.5

    lin, ang = G.drive_command(make_hand(cx + 0.15, cy))    # hand right
    assert ang < -0.5 and abs(lin) < 1e-9


def test_drive_limits():
    lin, ang = G.drive_command(make_hand(0.45, 0.0))
    assert math.hypot(lin, ang) <= 1.0 + 1e-9


def test_fist_and_pinch_stop_the_base():
    cx, cy = G.DRIVE_CENTER
    assert G.drive_command(make_hand(cx, cy - 0.2, pose='fist')) == (0, 0)
    assert G.drive_command(make_hand(cx, cy - 0.2, pose='pinch')) == (0, 0)


def test_arm_target_mapping():
    left = K.xyz_to_polar(*G.arm_target(make_hand(0.55, 0.5)))
    right = K.xyz_to_polar(*G.arm_target(make_hand(0.95, 0.5)))
    assert math.isclose(left[0], K.YAW_LIMIT)
    assert math.isclose(right[0], -K.YAW_LIMIT)

    high = G.arm_target(make_hand(0.75, 0.15))
    low = G.arm_target(make_hand(0.75, 0.85))
    assert math.isclose(high[2], K.Z_MAX) and math.isclose(low[2], K.Z_MIN)

    far = K.xyz_to_polar(*G.arm_target(make_hand(0.75, 0.5, size=0.05)))
    near = K.xyz_to_polar(*G.arm_target(make_hand(0.75, 0.5, size=0.30)))
    assert math.isclose(far[1], K.REACH_MIN)
    assert math.isclose(near[1], K.REACH_MAX)


def test_arm_targets_are_reachable():
    for x in (0.55, 0.65, 0.75, 0.85, 0.95):
        for y in (0.1, 0.5, 0.9):
            for s in (0.05, 0.13, 0.3):
                q, _ = K.ik_any_pitch(*G.arm_target(make_hand(x, y, s)))
                assert q is not None


def test_default_config_matches_constants():
    c = G.Config()
    assert c.drive_range == G.DRIVE_RANGE
    assert all(math.isclose(a, b) for a, b in zip(c.arm_x, G.ARM_X))
    assert all(math.isclose(a, b) for a, b in zip(c.arm_y, G.ARM_Y))


def test_sensitivity_needs_less_movement():
    cx, cy = G.DRIVE_CENTER
    hand = make_hand(cx, cy - 0.08)
    slow = G.drive_command(hand, G.Config(sensitivity=1.0))[0]
    fast = G.drive_command(hand, G.Config(sensitivity=2.0))[0]
    assert fast > slow > 0


def test_calibration_recentres_the_joystick():
    # User rests the left hand low and to the left
    rest = [make_hand(0.15, 0.70) for _ in range(5)]
    cfg = G.calibrate(rest, [])
    assert G.drive_command(make_hand(0.15, 0.70), cfg) == (0.0, 0.0)
    assert G.drive_command(make_hand(0.15, 0.50), cfg)[0] > 0.3
    # Without calibration the same resting hand would drive backwards
    assert G.drive_command(make_hand(0.15, 0.70))[0] < 0


def test_calibration_sets_mid_reach_at_resting_distance():
    rest = [make_hand(0.75, 0.5, size=0.20) for _ in range(5)]
    cfg = G.calibrate([], rest)
    reach = K.xyz_to_polar(*G.arm_target(make_hand(0.75, 0.5, size=0.20),
                                         cfg))[1]
    assert math.isclose(reach, (K.REACH_MIN + K.REACH_MAX) / 2, abs_tol=1e-6)


def test_config_json_round_trip():
    c = G.Config((0.2, 0.6), (0.7, 0.4), 0.15, 1.5)
    d = G.Config.from_json(c.to_json())
    assert d.drive_center == (0.2, 0.6) and d.arm_center == (0.7, 0.4)
    assert d.hand_size == 0.15 and d.sensitivity == 1.5
