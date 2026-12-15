"""Phase 1: the shipped config is valid, bad configs are refused, mocks behave."""

import copy
from pathlib import Path

import pytest
import yaml

from runtime_actuators.check import main as check_main
from runtime_actuators.config import (
    Check, Config, ConfigError, Emit, Move, Parallel, Pump, resources,
)
from runtime_actuators.mock_drivers import DriverError, MockDrivers

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
ACTUATORS = CONFIG_DIR / 'actuators.yaml'
ACTIONS = CONFIG_DIR / 'actions.yaml'


@pytest.fixture
def config():
    return Config.load(ACTUATORS, ACTIONS)


@pytest.fixture
def data():
    return (yaml.safe_load(ACTUATORS.read_text()), yaml.safe_load(ACTIONS.read_text()))


def _issues(actuators, actions):
    with pytest.raises(ConfigError) as err:
        Config.from_data(actuators, actions)
    return '\n'.join(err.value.issues)


def test_shipped_config_matches_the_robot(config):
    drivers = [a.driver for a in config.actuators.values()]
    assert drivers.count('feetech') == 7
    assert drivers.count('pwm') == 2
    assert sorted(a.id for a in config.actuators.values() if a.driver == 'pump') == [1, 2, 3]


def test_pick_pump_only_switches_pumps_on(config):
    steps = config.expand('pick_pump')
    assert isinstance(steps[0], Parallel) and len(steps[0].branches) == 3
    assert all(branch[0].enable for branch in steps[0].branches)
    assert steps[1] == Emit('clear_to_move')
    assert not any(a.startswith('face0.elevator') for a, _ in _sequence(steps))
    assert config.actions['pick_pump'].on_fail == 'release_pumps'


def test_prepare_pick_and_retract_arms(config):
    steps = config.expand('prepare_pick_pump')
    assert sorted(_sequence(steps)) == [('face0.door_arm_left', 'press'), ('face0.door_arm_right', 'press'),
                                        ('face0.elevator2', 'max')]
    assert steps[-1] == Emit('ready_to_dock')
    assert config.actions['prepare_pick_pump'].on_fail == 'retract_arms'
    seq = _sequence(config.expand('retract_arms'))
    assert seq[-1] == ('face0.elevator2', 'stow') and len(seq) == 3


def test_elevator_rest_is_pick_height(config):
    poses = config.actuators['face0.elevator'].poses
    assert poses['stow'] == poses['pick'] == 150.0


@pytest.mark.parametrize('face', ['face1', 'face2'])
def test_pick_side_requires_setpoint_and_load(config, face):
    steps = config.expand('pick_side', face=face)
    check = next(s for s in steps if isinstance(s, Check))
    assert check.at_setpoint and check.min_current
    assert resources(steps) == {f'{face}.grip_a', f'{face}.grip_b'}


def _sequence(steps):
    """(actuator, pose or None) of every move and pump, parallel branches in order."""
    out = []
    for step in steps:
        if isinstance(step, Parallel):
            for branch in step.branches:
                out += _sequence(branch)
        elif isinstance(step, (Move, Pump)):
            out.append((step.actuator, getattr(step, 'pose', None)))
    return out


def test_flip_ends_at_vertical_carry(config):
    assert _sequence(config.expand('flip')) == [
        ('face0.elevator', 'flip_clear'),
        ('face0.flipper', 'vertical'),
        ('face0.elevator', 'vertical_carry'),
    ]


def test_flip_back_clears_rotates_then_ends_at_pick_height(config):
    assert _sequence(config.expand('flip_back')) == [
        ('face0.elevator', 'flip_clear'),
        ('face0.flipper', 'horizontal'),
        ('face0.elevator', 'pick'),
    ]


def test_drop_pump_releases_then_returns_to_pick_height(config):
    sequence = _sequence(config.expand('drop_pump'))
    assert sequence[0] == ('face0.elevator', 'drop')
    assert [a for a, _ in sequence[1:]] == ['face0.pump1', 'face0.pump2', 'face0.pump3', 'face0.elevator']


def test_drop_vertical_touches_ground_and_returns_to_carry(config):
    assert _sequence(config.expand('drop_vertical', slot=2)) == [
        ('face0.elevator', 'vertical_drop'),
        ('face0.pump2', None),
        ('face0.elevator', 'vertical_carry'),
    ]


def test_last_vertical_drop_ends_at_flip_clear(config):
    assert _sequence(config.expand('drop_vertical_last', slot=3)) == [
        ('face0.elevator', 'vertical_drop'),
        ('face0.pump3', None),
        ('face0.elevator', 'flip_clear'),
    ]


def test_door_a_order(config):
    steps = config.expand('door_a')
    keys = _sequence(steps)
    expected = [
        ('face0.flipper', 'vertical'),
        ('face0.elevator', 'vertical_drop'),
        ('face0.pump1', None),
        ('face0.elevator', 'vertical_carry'),
        ('face0.flipper', 'horizontal'),
        ('face0.door_arm_left', 'out'),
        ('face0.pump3', None),
        ('face0.elevator2', 'up'),
    ]
    positions = [len(keys) - 1 - keys[::-1].index(k) for k in expected]
    assert positions == sorted(positions)
    assert steps[-1] == Emit('door_ready_to_drive')


def test_reset_leaves_every_servo_stowed_and_pumps_off(config):
    last = {}
    for actuator, pose in _sequence(config.expand('reset')):
        last[actuator] = pose
    for name, actuator in config.actuators.items():
        assert last[name] == (None if actuator.driver == 'pump' else 'stow'), name


def test_empty_side_goes_to_stow_after_failed_pick_and_drop(config):
    assert config.actions['pick_side'].on_fail == 'stow_side'
    assert set(_sequence(config.expand('drop_side', face='face1'))) == {
        ('face1.grip_a', 'stow'), ('face1.grip_b', 'stow')}


def test_identical_poses_are_allowed(data):
    actuators, actions = copy.deepcopy(data)
    actuators['actuators']['face0.elevator']['poses']['flip_clear'] = 80
    Config.from_data(actuators, actions)


def test_servo_without_stow_is_refused(data):
    actuators, actions = copy.deepcopy(data)
    del actuators['actuators']['face0.door_arm_left']['poses']['stow']
    assert 'missing `stow`' in _issues(actuators, actions)


def test_release_all_covers_every_pump_and_gripper(config):
    used = resources(config.expand('release_all'))
    expected = {n for n, a in config.actuators.items() if a.driver == 'pump' or 'grip' in n}
    assert used == expected


@pytest.mark.parametrize('mutate, expected', [
    (lambda a, _: a['actuators']['face1.grip_a']['poses'].update(grip=151), 'outside limits'),
    (lambda a, _: a['actuators']['face1.grip_a'].update(id=1), 'already used'),
    (lambda a, _: a['actuators']['face0.pump2'].update(id=1), 'already used'),
    (lambda a, _: a['actuators']['face1.grip_a']['limits'].update(min_deg=160), 'min_deg < max_deg'),
    (lambda a, _: a['actuators']['face1.grip_a']['limits'].update(max_speed_deg_s=300), 'ST3215 maximum'),
    (lambda a, _: a['actuators']['face1.grip_a'].update(min_grip_current_ma=-1), 'must be a positive'),
    (lambda a, _: a['actuators']['face0.elevator']['poses'].update(pick_raised=149), 'within the'),
    (lambda a, _: a['actuators']['face0.door_arm_left'].update(id=16), 'face0.door_arm_left.id'),
    (lambda a, _: a['actuators'].pop('face0.flipper'), 'unknown actuator `face0.flipper`'),
    (lambda _, b: b['actions']['flip']['steps'][0]['move'].update(pose='nope'), 'no pose `nope`'),
    (lambda _, b: b['actions']['flip']['steps'][0]['move'].update(actuator='face0.pump1'), 'is a pump'),
    (lambda _, b: b['actions']['flip'].pop('on_fail'), 'missing `on_fail`'),
    (lambda _, b: b['actions']['flip'].update(on_fail='nope'), 'unknown action `nope`'),
    (lambda _, b: b['actions']['pick_pump'].update(on_fail='flip_missing'), 'unknown action'),
    (lambda _, b: b['actions']['pick_side'].update(on_fail='pick_pump'), 'must itself have'),
    (lambda _, b: b['actions']['flip'].update(on_fail='release_pumps'), 'uses actuators'),
    (lambda _, b: b['actions']['flip'].update(best_effort='yes'), 'best_effort'),
    (lambda _, b: b['actions']['flip']['steps'].append({'call': 'flip'}), 'call cycle'),
    (lambda _, b: b['actions']['flip']['steps'].append({'dance': 1}), 'unknown step type'),
    (lambda _, b: b['actions']['flip']['steps'].append(
        {'pump': {'actuator': 'face0.pump1', True: True}}), 'use `enable`'),
    (lambda _, b: b['actions']['flip']['steps'].append({'parallel': [
        {'move': {'actuator': 'face0.flipper', 'pose': 'vertical'}},
        {'move': {'actuator': 'face0.flipper', 'pose': 'horizontal'}}]}), 'parallel branches'),
    (lambda _, b: b['actions']['flip']['steps'].append(
        {'check': {'actuators': ['face0.door_arm_left'], 'at_setpoint': True, 'min_current': False}}),
     'no feedback'),
    (lambda _, b: b['actions']['flip']['steps'].append(
        {'check': {'actuators': ['face0.flipper'], 'at_setpoint': True, 'min_current': True}}),
     'no min_grip_current_ma'),
    (lambda _, b: b['actions']['flip']['steps'].append(
        {'wait_event': {'name': 'never', 'timeout_s': 1.0}}), 'no action emits'),
    (lambda _, b: b['actions']['flip']['steps'].append(
        {'move': {'actuator': '{face}.grip_a', 'pose': 'stow'}}), 'unknown argument'),
    (lambda _, b: b['actions']['drop_side']['steps'].insert(
        0, {'call': {'action': 'stow_side', 'args': {'face': 'face0'}}}), 'not in'),
])
def test_bad_config_is_refused(data, mutate, expected):
    actuators, actions = copy.deepcopy(data)
    mutate(actuators, actions)
    assert expected in _issues(actuators, actions)


def test_all_problems_are_reported_together(data):
    actuators, actions = copy.deepcopy(data)
    actuators['actuators']['face1.grip_a']['poses']['grip'] = 999
    actions['actions']['flip']['on_fail'] = 'nope'
    text = _issues(actuators, actions)
    assert 'outside limits' in text and 'unknown action `nope`' in text


def test_duplicate_yaml_key_is_refused(tmp_path):
    bad = tmp_path / 'actuators.yaml'
    bad.write_text('actuators:\n  a.b: {driver: pump, id: 1, id: 2, settle_on_s: 0, settle_off_s: 0}\n')
    with pytest.raises(ConfigError, match='duplicate key'):
        Config.load(bad, ACTIONS)


def test_cli_exit_codes(tmp_path, capsys):
    assert check_main(['--actuators', str(ACTUATORS), '--actions', str(ACTIONS), '--list']) == 0
    assert 'OK: 12 actuators' in capsys.readouterr().out
    bad = tmp_path / 'actions.yaml'
    bad.write_text('actions:\n  x: {steps: [{wait: -1}], on_fail: none}\n')
    assert check_main(['--actuators', str(ACTUATORS), '--actions', str(bad)]) == 1
    assert 'INVALID' in capsys.readouterr().out


def test_mock_servo_reaches_target_at_limited_speed(config):
    mocks = MockDrivers(config)
    servo = mocks['face0.elevator']
    servo.command(150.0, speed_deg_s=1000.0)    # clamped to 280 deg/s
    mocks.advance(0.1)
    assert servo.position_deg == pytest.approx(48.0)
    assert not servo.settled()
    mocks.advance(1.0)
    assert servo.position_deg == pytest.approx(150.0) and servo.settled()


def test_mock_refuses_a_target_outside_limits(config):
    with pytest.raises(DriverError, match='outside limits'):
        MockDrivers(config)['face1.grip_a'].command(151.0)


def test_mock_grab_with_box_reaches_setpoint_and_load(config):
    mocks = MockDrivers(config)
    servo = mocks['face1.grip_a']
    servo.set_contact(119.0, 350.0)             # within the 3 deg tolerance of grip = 120
    servo.command(120.0)
    mocks.advance(1.0)
    assert servo.settled() and servo.current_ma == 350.0
    servo.command(45.0)                         # stowing releases the box
    mocks.advance(1.0)
    assert servo.position_deg == pytest.approx(45.0) and servo.current_ma == 0.0


def test_mock_empty_grab_has_no_load_and_blocked_grab_never_settles(config):
    mocks = MockDrivers(config)
    empty, blocked = mocks['face1.grip_a'], mocks['face1.grip_b']
    blocked.set_contact(100.0, 45.0)
    empty.command(120.0)
    blocked.command(120.0)
    mocks.advance(1.0)
    assert empty.settled() and empty.current_ma == 0.0
    assert not blocked.settled() and blocked.position_deg == pytest.approx(100.0)


def test_mock_pwm_has_no_feedback_and_uses_travel_time(config):
    mocks = MockDrivers(config)
    arm = mocks['face0.door_arm_left']
    arm.command(90.0)
    assert arm.position_deg is None and arm.current_ma is None and not arm.settled()
    mocks.advance(0.3)
    assert arm.settled()


def test_mock_power_cut_stops_everything_and_nothing_moves_after(config):
    mocks = MockDrivers(config)
    servo, pump = mocks['face0.elevator'], mocks['face0.pump1']
    pump.set(True)
    servo.command(150.0)
    mocks.advance(0.1)
    mocks.cut_power()
    assert not pump.enabled
    with pytest.raises(DriverError):
        servo.command(100.0)
    with pytest.raises(DriverError):
        pump.set(True)
    mocks.restore_power()
    held = servo.position_deg
    mocks.advance(1.0)
    assert servo.position_deg == held and not pump.enabled
