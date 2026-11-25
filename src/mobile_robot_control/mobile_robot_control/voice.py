# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Voice command vocabulary, independent of audio and ROS.

Recognition is restricted to these phrases (plus "[unk]" for anything
else), so ordinary talk does not turn into commands. "stop" works on its
own; every other command starts with "robot".
"""

# Drop-off and pickup staging poses in the map (as in the mission)
PICKUP = (1.475, -0.30, 0.0)
DROP = (-1.475, 0.0, 3.14159)

# phrase -> (action, argument)
COMMANDS = {
    'stop': ('mode', 'stopped'),
    'robot stop': ('mode', 'stopped'),
    'robot automatic': ('mode', 'auto'),
    'robot gestures': ('mode', 'gesture'),
    'robot gesture mode': ('mode', 'gesture'),
    'robot keyboard': ('mode', 'keyboard'),
    'robot home': ('arm_home', None),
    'robot arm home': ('arm_home', None),
    'robot grab': ('assist', {'task': 'grab'}),
    'robot pick up': ('assist', {'task': 'grab'}),
    'robot place': ('assist', {'task': 'place'}),
    'robot put down': ('assist', {'task': 'place'}),
    'robot go to pick up': ('assist', {'task': 'goto', 'x': PICKUP[0],
                                       'y': PICKUP[1], 'yaw': PICKUP[2]}),
    'robot go to drop': ('assist', {'task': 'goto', 'x': DROP[0],
                                    'y': DROP[1], 'yaw': DROP[2]}),
    'robot faster': ('speed', +0.03),
    'robot slower': ('speed', -0.03),
    'robot calibrate': ('calibrate', None),
}

# What the GUI shows for each action
LABELS = {
    'mode': {'stopped': 'Stop', 'auto': 'Automatic',
             'gesture': 'Manual: gestures', 'keyboard': 'Manual: keyboard'},
    'arm_home': 'Arm home',
    'speed': {+0.03: 'Faster', -0.03: 'Slower'},
    'calibrate': 'Calibrate hands',
}

MIN_CONFIDENCE = 0.6


def grammar():
    """Phrase list for a restricted Vosk recognizer."""
    return sorted(COMMANDS) + ['[unk]']


def interpret(result):
    """The command in a Vosk result dict (with per-word confidences), or
    None. Partial matches, unknown words and unsure words are rejected."""

    # Unrecognised sounds before or after the command (a breath, "hey",
    # "please") are fine; inside it they are not
    tokens = (result.get('text') or '').split()
    while tokens and tokens[0] == '[unk]':
        tokens.pop(0)
    while tokens and tokens[-1] == '[unk]':
        tokens.pop()
    text = ' '.join(tokens)
    if not text or text not in COMMANDS:
        return None
    words = [w for w in (result.get('result') or [])
             if w.get('word') != '[unk]']
    if words and min(w.get('conf', 0.0) for w in words) < MIN_CONFIDENCE:
        return None
    return text, COMMANDS[text]


def label(action, arg):
    if action == 'assist':
        return {'grab': 'Auto grab', 'place': 'Auto place'}.get(
            arg['task'], 'Drive to ' + ('pickup' if arg.get('x', 0) > 0
                                        else 'drop'))
    entry = LABELS.get(action)
    if isinstance(entry, dict):
        return entry.get(arg, action)
    return entry or action
