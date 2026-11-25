# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0

from mobile_robot_control import voice as V


def res(text, conf=0.95):
    return {'text': text,
            'result': [{'word': w, 'conf': conf} for w in text.split()]}


def test_stop_works_alone():
    assert V.interpret(res('stop')) == ('stop', ('mode', 'stopped'))


def test_commands_need_the_robot_prefix():
    assert V.interpret(res('grab')) is None
    assert V.interpret(res('robot grab'))[1] == ('assist', {'task': 'grab'})


def test_unknown_and_unsure_speech_is_ignored():
    assert V.interpret(res('[unk]')) is None
    assert V.interpret(res('robot [unk]')) is None
    assert V.interpret(res('')) is None
    assert V.interpret(res('robot automatic', conf=0.4)) is None


def test_goto_targets_are_the_staging_poses():
    _, (action, arg) = V.interpret(res('robot go to pick up'))
    assert action == 'assist' and (arg['x'], arg['y']) == V.PICKUP[:2]
    assert V.label(action, arg) == 'Drive to pickup'
    _, (action, arg) = V.interpret(res('robot go to drop'))
    assert V.label(action, arg) == 'Drive to drop'


def test_grammar_has_all_phrases_and_unk():
    g = V.grammar()
    assert '[unk]' in g and set(V.COMMANDS) <= set(g)


def test_labels():
    assert V.label('mode', 'auto') == 'Automatic'
    assert V.label('speed', -0.03) == 'Slower'
    assert V.label('arm_home', None) == 'Arm home'


def test_unknown_sounds_around_a_command_are_allowed():
    r = {'text': '[unk] robot grab [unk]',
         'result': [{'word': '[unk]', 'conf': 0.3},
                    {'word': 'robot', 'conf': 0.9},
                    {'word': 'grab', 'conf': 0.9},
                    {'word': '[unk]', 'conf': 0.2}]}
    assert V.interpret(r)[0] == 'robot grab'


def test_unknown_sounds_inside_a_command_are_not():
    assert V.interpret(res('robot [unk] grab')) is None
    assert V.interpret(res('place robot [unk]')) is None
