"""Scenario loading, half-table checks and post-match logic (no ROS needed)."""

import math
from pathlib import Path

import pytest

from robot_application.post_match import footprint, inside_margin, plan_tasks
from robot_application.scenario import (
    ScenarioError, drive_target, expect_ok, load_scenario, parse_step, robot_yaw, summarize,
)
from table_sim.field import Field, default_field_file

SCENARIOS = Path(__file__).resolve().parents[1] / 'config' / 'test_matches'


@pytest.fixture(scope='module')
def field():
    return Field(default_field_file())


def scenario(steps, **extra):
    return {'name': 't', 'team': 'yellow', 'steps': steps, **extra}


@pytest.mark.parametrize('path', sorted(SCENARIOS.glob('*.yaml')), ids=lambda p: p.stem)
def test_shipped_scenarios_load(path, field):
    sc = load_scenario(path, field)
    assert sc.steps and sc.wall_x == pytest.approx(1.56)


def test_robot_yaw_from_face_heading():
    assert robot_yaw(math.pi, 0) == pytest.approx(math.pi)
    assert robot_yaw(math.pi, 1) == pytest.approx(math.radians(60))
    assert robot_yaw(0.0, 2) == pytest.approx(math.radians(120))


def test_stop_at_pre_ends_at_the_approach_point(field):
    sc = load_scenario(scenario([{'goto': {'pick': 'P6', 'face': 0, 'approach': '-x', 'stop_at_pre': True}},
                                 {'goto': {'pick': 'P6', 'face': 0, 'approach': '-x', 'pre_dist': 0}}]), field)
    a, b = (s.target for s in sc.steps)
    assert a.navigate_only and not b.navigate_only
    assert (a.x, a.y) == (b.pre_x, b.pre_y) == (b.x, b.y) or math.hypot(a.x - b.x, a.y - b.y) == pytest.approx(0.20)


def test_pick_goto_puts_the_face_on_the_stack(field):
    sc = load_scenario(scenario([{'goto': {'pick': 'P1', 'face': 1}}]), field)
    t = sc.steps[0].target
    stack = field.stack(field.name_by_label()['P1'])
    # face 1 points at the stack: robot yaw + 120 deg = direction robot -> stack
    heading = t.yaw + math.radians(120)
    to_stack = math.atan2(stack.y - t.y, stack.x - t.x)
    assert math.cos(heading - to_stack) == pytest.approx(1.0, abs=1e-6)
    assert math.hypot(t.pre_x - t.x, t.pre_y - t.y) == pytest.approx(0.20)


def test_centre_stack_only_from_the_yellow_side_on_the_half_table(field):
    load_scenario(scenario([{'goto': {'pick': 'P5', 'face': 0, 'approach': '-x'}}]), field)
    with pytest.raises(ScenarioError, match='half-table wall'):
        load_scenario(scenario([{'goto': {'pick': 'P5', 'face': 0, 'approach': '+x'}}]), field)
    load_scenario(scenario([{'goto': {'pick': 'P5', 'face': 0, 'approach': '+x'}}],
                           half_table=False), field)


def test_blue_side_stack_refused_on_the_half_table(field):
    with pytest.raises(ScenarioError, match='half-table wall'):
        load_scenario(scenario([{'goto': {'pick': 'P9', 'face': 1}}]), field)


@pytest.mark.parametrize('step, message', [
    ({'goto': {'pick': 'P42'}}, 'unknown stack'),
    ({'goto': {'dock': 'Y9'}}, 'no dock pose'),
    ({'goto': {'pick': 'P1', 'face': 3}}, 'face must be'),
    ({'goto': {'pick': 'P1', 'approach': '+x'}}, 'cannot be approached'),
    ({'jump': 1}, 'unknown step'),
    ({'drive': {'face': 0}}, 'forward and/or lateral'),
    ({'action': {'args': {}}}, 'needs a name'),
    ({'action': {'name': 'flip', 'policy': 'later'}}, 'policy'),
])
def test_bad_steps_are_refused(step, message, field):
    with pytest.raises(ScenarioError, match=message):
        parse_step(1, step, field, 'yellow', 1.56)


def test_drive_is_relative_to_the_face():
    x, y, yaw = drive_target((1.0, 1.0, 0.0), 0.1, 0.0, 1)       # face 1 points to 120 deg
    assert (x, y) == pytest.approx((1.0 - 0.05, 1.0 + 0.1 * math.sin(math.radians(120))))
    assert yaw == 0.0
    x, y, _ = drive_target((1.0, 1.0, math.pi / 2), 0.0, 0.1, 0)  # lateral = left of the face
    assert (x, y) == pytest.approx((0.9, 1.0))


def test_expect(field):
    plain = parse_step(1, {'action': 'flip'}, field, 'yellow', None)
    assert expect_ok(plain, 'succeeded', 'ok') and not expect_ok(plain, 'failed', 'blocked')
    empty = parse_step(1, {'action': {'name': 'pick_side', 'args': {'face': 'face1'},
                                      'expect': {'outcome': 'failed', 'reason': 'empty'}}},
                       field, 'yellow', None)
    assert expect_ok(empty, 'failed', 'empty') and not expect_ok(empty, 'failed', 'blocked')


def test_summary_counts_and_times():
    runs = [[{'index': 1, 'label': 'a', 'ok': True, 'duration_s': 1.0},
             {'index': 2, 'label': 'b', 'ok': False, 'duration_s': 5.0}],
            [{'index': 1, 'label': 'a', 'ok': True, 'duration_s': 3.0}]]
    rows = summarize(runs)
    assert rows[0] == {'index': 1, 'label': 'a', 'passed': 2, 'ran': 2,
                       'mean_s': 2.0, 'min_s': 1.0, 'max_s': 3.0}
    assert rows[1]['passed'] == 0 and rows[1]['mean_s'] is None


# ------------------------------------------------------------ post-match --

def _margin(field, x, y, yaw):
    zone = field.start_zones['yellow'].poly
    poly = footprint(x, y, yaw, 0.22, 0.08, [0, 120, 240])
    return inside_margin(poly, zone.min(axis=0), zone.max(axis=0))


def test_robot_at_the_start_pose_is_inside(field):
    assert _margin(field, *field.start_pose('yellow')) > 0.0


def test_robot_half_out_of_the_zone_is_outside(field):
    assert _margin(field, 0.45, 1.0, 0.0) < 0.0          # zone ends at x = 0.5
    assert _margin(field, 0.25, 0.80, 0.0) < 0.0         # zone ends at y = 0.75


def test_plan_tasks():
    tasks = ['golden_egg', 'ball_launcher']
    plan = plan_tasks(True, True, tasks, {'golden_egg'})
    assert plan[0][1] is True and plan[1] == ('ball_launcher', False,
                                              'not defined in actions.yaml yet')
    assert all(not run for _t, run, _w in plan_tasks(False, True, tasks, set(tasks)))
    assert plan_tasks(True, False, tasks, set(tasks))[0][2] == 'robot pose unknown'


def test_pre_pose_off_the_table_is_refused(field):
    with pytest.raises(ScenarioError, match='pre-pose footprint is .* off the table'):
        parse_step(1, {'goto': {'dock': 'YC4', 'face': 0}}, field, 'yellow', 1.56)
    step = parse_step(1, {'goto': {'dock': 'YC4', 'face': 0, 'pre_dist': 0.05}},
                      field, 'yellow', 1.56)
    assert math.hypot(step.target.pre_x - step.target.x,
                      step.target.pre_y - step.target.y) == pytest.approx(0.05)
