"""Phase 5b: the Check actuators self-test."""

import pytest

from runtime_actuators.engine import Policy, REASON_INVALID
from runtime_actuators.config import Move
from runtime_actuators.self_test import format_checks, run_self_test, steps_for
from test_engine import Rig


@pytest.fixture
def rig():
    return Rig()


def run(rig, **kwargs):
    return {c.name: c for c in run_self_test(rig.engine, rig.config, wait=rig.finish, **kwargs)}


def test_every_actuator_passes_on_healthy_hardware(rig):
    checks = run(rig)
    assert set(checks) == set(rig.config.actuators)
    assert all(c.ok for c in checks.values()), format_checks(checks.values())
    assert checks['face1.grip_a'].position_deg == pytest.approx(45.0, abs=3.0)
    assert checks['face0.pump1'].detail == 'command sent (no feedback)'
    assert rig.drivers['face0.pump1'].enabled is False


def test_small_move_stays_inside_the_limits(rig):
    for actuator in rig.config.actuators.values():
        for step in steps_for(actuator):
            if isinstance(step, Move) and actuator.max_deg > actuator.min_deg:
                assert actuator.min_deg <= step.target_deg <= actuator.max_deg


def test_blocked_and_dead_servos_fail_and_the_others_still_run(rig):
    rig.drivers['face1.grip_a'].set_contact(46.0, 900.0)    # stow 45, probe 50, tolerance 3
    rig.drivers['face0.flipper'].cut_power()
    checks = run(rig)
    assert not checks['face1.grip_a'].ok
    assert not checks['face0.flipper'].ok
    assert checks['face2.grip_b'].ok and checks['face0.elevator'].ok
    assert 'FAIL face1.grip_a' in format_checks(checks.values())


def test_hot_servo_fails_with_telemetry(rig):
    checks = run(rig, names=['face1.grip_b'],
                 telemetry=lambda _a: {'temperature_c': 65, 'voltage_v': 8.2, 'error_flags': 1})
    check = checks['face1.grip_b']
    assert not check.ok and 'hot' in check.detail and 'error flags' not in check.detail


def test_busy_actuator_is_reported_not_run(rig):
    rig.submit('pick_side', scale=0.05, face='face1')
    checks = run(rig, names=['face1.grip_a', 'face0.pump1'])
    assert not checks['face1.grip_a'].ok and 'not run' in checks['face1.grip_a'].detail
    assert checks['face0.pump1'].ok


def test_submit_steps_refuses_targets_outside_limits(rig):
    refused = rig.engine.submit_steps('x', [Move('face1.grip_a', 'x', 170.0)])
    assert not refused.accepted and refused.reason == REASON_INVALID
    assert Policy.REJECT == 0
