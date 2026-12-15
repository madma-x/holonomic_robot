"""Check actuators: how the self-test answer is shown and when it blocks arming."""

import math
from types import SimpleNamespace

from robot_gui.ros_interface import format_self_test

NAN = math.nan


def response(**kw):
    base = dict(success=True, message='all 2 actuators OK', names=[], drivers=[], ok=[],
                details=[], position_deg=[], current_ma=[], temperature_c=[], voltage_v=[])
    base.update(kw)
    return SimpleNamespace(**base)


def test_failures_listed_first_with_measurements():
    r = response(success=False, message='1 of 2 failed: face1.grip_a',
                 names=['face0.pump1', 'face1.grip_a'], drivers=['pump', 'feetech'],
                 ok=[True, False], details=['command sent (no feedback)', 'blocked: at 46 deg'],
                 position_deg=[NAN, 46.0], current_ma=[NAN, 897.0], temperature_c=[NAN, 31.0],
                 voltage_v=[NAN, 7.6])
    ok, summary, lines = format_self_test(r)
    assert ok is False and summary.startswith('1 of 2 failed')
    assert lines[0] == 'FAIL face1.grip_a: blocked: at 46 deg (46 deg, 897 mA, 31 C, 7.6 V)'
    assert lines[1] == 'OK   face0.pump1: command sent (no feedback)'


def test_refused_test_neither_blocks_nor_clears_arming():
    ok, summary, lines = format_self_test(
        response(success=False, message='refused: match running (EARLY)'))
    assert ok is None and lines == []


def test_no_answer_is_a_failure():
    assert format_self_test(None, 'timeout')[:2] == (False, 'FAILED: timeout')
