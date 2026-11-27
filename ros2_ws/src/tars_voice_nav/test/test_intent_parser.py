"""Unit tests for VoiceIntentParser and Vosk grammar generation."""

import json
import os
import sys

sys.path.insert(
    0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
)

from tars_voice_nav.core.intent_parser import (
    IntentType,
    VoiceCommand,
    VoiceIntentParser,
)


def test_basic_motion_commands():
    parser = VoiceIntentParser(linear_speed=0.18, angular_speed=0.65)

    fwd = parser.parse('Go Forward!')
    assert fwd.intent == IntentType.MOVE
    assert fwd.linear_x == 0.18
    assert fwd.angular_z == 0.0

    back = parser.parse('reverse')
    assert back.intent == IntentType.MOVE
    assert back.linear_x < 0.0

    left = parser.parse('turn left')
    assert left.intent == IntentType.MOVE
    assert left.linear_x == 0.0
    assert left.angular_z == 0.65

    right = parser.parse('turn right')
    assert right.intent == IntentType.MOVE
    assert right.linear_x == 0.0
    assert right.angular_z == -0.65


def test_stop_and_emergency_stop():
    parser = VoiceIntentParser(wake_word='tars')

    # Safety-critical stops bypass wake word
    stop_cmd = parser.parse('stop')
    assert stop_cmd.intent == IntentType.STOP

    estop = parser.parse('emergency stop')
    assert estop.intent == IntentType.EMERGENCY_STOP

    # Non-emergency commands require wake word when configured
    ignored = parser.parse('go forward')
    assert ignored.intent == IntentType.UNKNOWN

    accepted = parser.parse('tars go forward')
    assert accepted.intent == IntentType.MOVE
    assert accepted.linear_x > 0.0


def test_speed_scaling_bounds():
    parser = VoiceIntentParser(
        linear_speed=0.18, min_linear_speed=0.08, max_linear_speed=0.22
    )
    up = parser.parse('faster')
    assert up.intent == IntentType.SPEED_UP
    assert up.linear_x == 0.22

    up_clamped = parser.parse('speed up')
    assert up_clamped.linear_x == 0.22

    down = parser.parse('slow down')
    assert down.intent == IntentType.SLOW_DOWN
    assert down.linear_x < 0.22


def test_waypoint_navigation_and_aliases():
    parser = VoiceIntentParser()

    nav_kitchen = parser.parse('navigate to the kitchen')
    assert nav_kitchen.intent == IntentType.NAV_WAYPOINT
    assert nav_kitchen.waypoint == 'kitchen'

    nav_dock = parser.parse('go to charging station')
    assert nav_dock.intent == IntentType.NAV_WAYPOINT
    assert nav_dock.waypoint == 'charging_dock'

    nav_home = parser.parse('return home')
    assert nav_home.intent == IntentType.NAV_WAYPOINT
    assert nav_home.waypoint == 'home'

    # 9-ward floorplan aliases
    for phrase, expected in [
        ('go to ward 1', 'office'),
        ('go to house', 'house'),
        ('navigate to school', 'school'),
        ('go to office two', 'office_2'),
        ('go to hospital', 'hospital'),
        ('go to market', 'market'),
        ('go to shop', 'shop'),
        ('go to playground', 'playground'),
        ('go to ward 9', 'playground'),
    ]:
        res = parser.parse(phrase)
        assert res.intent == IntentType.NAV_WAYPOINT
        assert res.waypoint == expected

    cancel = parser.parse('cancel navigation')
    assert cancel.intent == IntentType.CANCEL_NAV


def test_json_roundtrip_and_vosk_grammar():
    parser = VoiceIntentParser()
    cmd = parser.parse('go to office')
    restored = VoiceCommand.from_json(cmd.to_json())
    assert restored.intent == IntentType.NAV_WAYPOINT
    assert restored.waypoint == 'office'

    grammar = json.loads(parser.get_vosk_grammar())
    assert 'go forward' in grammar
    assert 'emergency stop' in grammar
    assert '[unk]' in grammar
