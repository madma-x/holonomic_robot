"""Phase 3: asynchronous jobs, locks, cancel, failures, safety recovery."""

import copy
from pathlib import Path

import pytest
import yaml

from runtime_actuators.backends import MockBackend
from runtime_actuators.config import Config
from runtime_actuators.engine import (
    ActionEngine, CANCELLED, FAILED, OpResult, PREEMPTED, Policy, REASON_BLOCKED, REASON_CONFLICT,
    REASON_EMPTY, REASON_HARDWARE, REASON_INVALID, REASON_MATCH_OVER, REASON_MISALIGNED,
    REASON_NOT_READY,
    REASON_TIMEOUT, SAFETY, STATE_READY, STATE_RECOVERING, STATE_SAFETY_OFF, SUCCEEDED,
)
from runtime_actuators.mock_drivers import MockDrivers
from runtime_actuators.run import main as run_main, parse_action_args

CONFIG = Path(__file__).resolve().parents[1] / 'config'
DT = 0.005


class Rig:
    def __init__(self, config=None, safe=True):
        self.config = config or Config.load(CONFIG / 'actuators.yaml', CONFIG / 'actions.yaml')
        self.drivers = MockDrivers(self.config, start_at_stow=True)
        self.events = []
        self.engine = ActionEngine(self.config, MockBackend(self.config, self.drivers),
                                   lambda: self.drivers.clock.now, on_event=self.events.append,
                                   safe=safe)

    def step(self, seconds):
        for _ in range(round(seconds / DT)):
            self.drivers.advance(DT)
            self.engine.tick()

    def finish(self, job_id, limit=30.0):
        for _ in range(round(limit / DT)):
            result = self.engine.result(job_id)
            if result is not None:
                return result
            self.drivers.advance(DT)
            self.engine.tick()
        raise AssertionError(f'job {job_id} never finished')

    def submit(self, action, policy=Policy.REJECT, scale=1.0, **args):
        submission = self.engine.submit(action, args, policy, scale)
        assert submission.accepted, submission.message
        return submission.job_id

    def grip_box(self, face, current=350.0):
        for side in 'ab':
            self.drivers[f'{face}.grip_{side}'].set_contact(120.0, current)

    def position(self, name):
        return self.drivers[name].position_deg

    def kinds(self, job_id):
        return [e.kind for e in self.events if e.job_id == job_id]


@pytest.fixture
def rig():
    return Rig()


def test_good_grab_signals_clear_to_move(rig):
    rig.grip_box('face1')
    result = rig.finish(rig.submit('pick_side', face='face1'))
    assert result.success and result.events == ('clear_to_move',)
    assert rig.position('face1.grip_a') == pytest.approx(120.0)
    kinds = rig.kinds(result.job_id)
    assert kinds.index('event') < kinds.index('job_done')


def test_slow_grab_is_judged_after_the_gripper_stopped(rig):
    rig.grip_box('face1')           # inside tolerance at 117 deg, box contact at 120 deg
    result = rig.finish(rig.submit('pick_side', scale=0.05, face='face1'))
    assert result.success, result.message


def test_empty_grab_is_reported_and_grippers_stow(rig):
    result = rig.finish(rig.submit('pick_side', face='face1'))
    assert (result.outcome, result.reason) == (FAILED, REASON_EMPTY)
    assert result.cleanup_ok and 'clear_to_move' not in result.events
    assert rig.position('face1.grip_a') == pytest.approx(45.0, abs=3.0)
    assert rig.position('face1.grip_b') == pytest.approx(45.0, abs=3.0)


def test_one_loaded_gripper_is_misaligned(rig):
    rig.drivers['face1.grip_a'].set_contact(120.0, 350.0)
    result = rig.finish(rig.submit('pick_side', face='face1'))
    assert (result.outcome, result.reason) == (FAILED, REASON_MISALIGNED)
    assert rig.position('face1.grip_a') == pytest.approx(45.0, abs=3.0)


def test_blocked_gripper_fails_and_both_stow(rig):
    rig.drivers['face1.grip_a'].set_contact(80.0, 900.0)
    result = rig.finish(rig.submit('pick_side', face='face1'))
    assert (result.outcome, result.reason) == (FAILED, REASON_BLOCKED)
    assert 'grip_a' in result.failed_step
    assert rig.position('face1.grip_a') == pytest.approx(45.0, abs=3.0)
    assert rig.position('face1.grip_b') == pytest.approx(45.0, abs=3.0)


def test_failed_parallel_step_stops_its_sibling(rig):
    rig.drivers['face1.grip_a'].cut_power()
    job = rig.submit('pick_side', face='face1', scale=0.1)
    rig.step(DT * 2)
    assert rig.drivers['face1.grip_b'].target_deg != 120.0
    result = rig.finish(job)
    assert (result.outcome, result.reason) == (FAILED, REASON_HARDWARE)


def test_two_faces_run_at_the_same_time(rig):
    rig.grip_box('face1')
    rig.grip_box('face2')
    start = rig.drivers.clock.now
    first = rig.submit('pick_side', face='face1')
    second = rig.submit('pick_side', face='face2')
    a, b = rig.finish(first), rig.finish(second)
    assert a.success and b.success
    assert rig.drivers.clock.now - start < a.duration_s + b.duration_s - 0.1


def test_pump_face_and_side_face_overlap(rig):
    rig.grip_box('face2')
    first = rig.submit('pick_pump')
    second = rig.submit('pick_side', face='face2')
    assert rig.finish(first).success and rig.finish(second).success


def test_same_actuator_is_rejected(rig):
    job = rig.submit('pick_side', face='face1')
    other = rig.engine.submit('stow_side', {'face': 'face1'})
    assert not other.accepted and other.reason == REASON_CONFLICT and f'job {job}' in other.message


def test_queue_is_first_in_first_out(rig):
    rig.grip_box('face1')
    rig.grip_box('face2')
    first = rig.submit('pick_side', face='face1')
    wide = rig.submit('release_all', policy=Policy.QUEUE)
    # face2 is free now, but must not overtake release_all, which also needs it
    late = rig.submit('pick_side', policy=Policy.QUEUE, face='face2')
    rig.step(DT)
    assert 'job_started' not in rig.kinds(late)
    for job in (first, wide, late):
        assert rig.finish(job).success
    started = [e.job_id for e in rig.events if e.kind == 'job_started']
    assert started == [first, wide, late]


def test_preempt_stops_the_job_without_its_cleanup(rig):
    job = rig.submit('pick_side', scale=0.1, face='face1')
    rig.step(0.2)
    release = rig.submit('release_all', policy=Policy.PREEMPT)
    result = rig.engine.result(job)
    assert result.outcome == PREEMPTED and 'cleanup' not in rig.kinds(job)
    assert rig.finish(release).success
    assert rig.position('face1.grip_a') == pytest.approx(45.0, abs=3.0)


def test_cancel_reaches_hardware_then_runs_cleanup(rig):
    job = rig.submit('pick_side', scale=0.1, face='face1')
    rig.step(0.5)
    position = rig.position('face1.grip_a')
    assert 45.0 < position < 120.0
    assert rig.engine.cancel(job)
    assert rig.drivers['face1.grip_a'].target_deg != 120.0
    result = rig.finish(job)
    assert result.outcome == CANCELLED and 'cleanup' in rig.kinds(job)
    assert rig.position('face1.grip_a') == pytest.approx(45.0, abs=3.0)


def test_cancel_a_queued_job(rig):
    rig.submit('pick_side', face='face1')
    queued = rig.submit('stow_side', policy=Policy.QUEUE, face='face1')
    assert rig.engine.cancel(queued)
    assert rig.engine.result(queued).outcome == CANCELLED


def test_release_all_continues_past_a_dead_gripper(rig):
    for pump in ('face0.pump1', 'face0.pump2', 'face0.pump3'):
        rig.drivers[pump].set(True)
    rig.drivers['face2.grip_a'].cut_power()
    result = rig.finish(rig.submit('release_all'))
    assert (result.outcome, result.reason) == (FAILED, REASON_HARDWARE)
    assert not any(rig.drivers[p].enabled for p in ('face0.pump1', 'face0.pump2', 'face0.pump3'))
    assert rig.position('face2.grip_b') == pytest.approx(45.0, abs=3.0)


def test_reset_never_rotates_the_flipper_if_the_elevator_failed(rig):
    rig.drivers['face0.flipper'].command(180.0)
    rig.step(1.0)
    rig.drivers['face0.elevator'].cut_power()
    result = rig.finish(rig.submit('reset'))
    assert result.outcome == FAILED
    assert rig.position('face0.flipper') == pytest.approx(180.0)
    assert rig.position('face1.grip_a') == pytest.approx(45.0, abs=3.0)     # independent branch still ran


def test_safety_cut_aborts_without_cleanup_and_refuses_new_jobs(rig):
    job = rig.submit('pick_side', scale=0.1, face='face1')
    queued = rig.submit('stow_side', policy=Policy.QUEUE, face='face1')
    rig.step(0.3)
    rig.drivers.cut_power()
    rig.engine.set_safety(False)
    assert rig.engine.result(job).outcome == SAFETY
    assert rig.engine.result(queued).outcome == SAFETY
    assert 'cleanup' not in rig.kinds(job)
    refused = rig.engine.submit('pick_pump')
    assert not refused.accepted and refused.reason == REASON_NOT_READY


def test_match_over_stops_every_job_and_refuses_until_reset(rig):
    running = rig.submit('flip', scale=0.1)
    queued = rig.submit('release_pumps', policy=Policy.QUEUE)
    rig.step(0.2)
    rig.engine.set_match_over(True)
    for job in (running, queued):
        result = rig.engine.result(job)
        assert (result.outcome, result.reason) == (CANCELLED, REASON_MATCH_OVER)
    assert 'cleanup' not in rig.kinds(running)
    stopped_at = rig.position('face0.elevator')
    rig.step(0.5)
    assert rig.position('face0.elevator') == pytest.approx(stopped_at, abs=0.5)
    refused = rig.engine.submit('release_all')
    assert not refused.accepted and refused.reason == REASON_MATCH_OVER
    rig.engine.set_match_over(False)
    assert rig.finish(rig.submit('reset')).success


def test_driver_seeing_the_safety_cut_first_is_still_a_safety_abort(rig):
    job = rig.submit('pick_side', scale=0.1, face='face1')
    rig.step(0.1)
    rig.engine.backend.poll_move = lambda _op, _now: OpResult(False, SAFETY, 'Safety cut during move.')
    result = rig.finish(job)
    assert (result.outcome, result.reason) == (SAFETY, SAFETY)
    assert 'cleanup' not in rig.kinds(job)


def test_safety_removed_reinit_then_every_actuator_stows(rig):
    for name, target in (('face0.flipper', 180.0), ('face0.elevator', 100.0), ('face1.grip_a', 120.0)):
        rig.drivers[name].command(target)
    rig.step(1.0)
    rig.drivers.cut_power()
    rig.engine.set_safety(False)
    rig.step(0.5)
    rig.drivers.restore_power()
    rig.engine.set_safety(True)
    assert rig.engine.state == STATE_RECOVERING
    rig.step(5.0)
    assert rig.engine.state == STATE_READY
    for name, actuator in rig.config.actuators.items():
        if actuator.driver == 'feetech':
            assert rig.position(name) == pytest.approx(actuator.poses['stow'], abs=actuator.tolerance_deg), name


def test_recovery_waits_for_servos_then_reports_the_missing_one(rig):
    rig.drivers.cut_power()
    rig.engine.set_safety(False)
    rig.drivers.restore_power()
    rig.drivers['face2.grip_b'].cut_power()
    rig.engine.set_safety(True)
    rig.step(1.0)
    assert rig.engine.state == STATE_RECOVERING and not rig.kinds(1)
    rig.step(8.0)
    assert rig.engine.state == STATE_READY
    result = rig.engine.result(1)
    assert result.action == 'reset' and result.outcome == FAILED
    assert any('reset without: face2.grip_b' in e.message for e in rig.events)


def test_safety_cut_during_recovery(rig):
    rig.drivers['face0.elevator'].command(150.0)
    rig.step(1.0)
    rig.engine.set_safety(False)
    rig.engine.set_safety(True)
    rig.step(0.02)
    rig.engine.set_safety(False)
    assert rig.engine.state == STATE_SAFETY_OFF
    rig.step(0.2)
    assert rig.engine.state == STATE_SAFETY_OFF and rig.engine.idle()


def test_speed_scale_slows_moves(rig):
    fast = rig.finish(rig.submit('stow_side', face='face1'))
    rig.drivers['face1.grip_a'].command(120.0)
    rig.drivers['face1.grip_b'].command(120.0)
    rig.step(1.0)
    normal = rig.finish(rig.submit('stow_side', face='face1'))
    rig.drivers['face1.grip_a'].command(120.0)
    rig.drivers['face1.grip_b'].command(120.0)
    rig.step(1.0)
    slow = rig.finish(rig.submit('stow_side', scale=0.5, face='face1'))
    assert fast.success and slow.duration_s > 1.8 * normal.duration_s


@pytest.mark.parametrize('action, args, scale', [
    ('nope', {}, 1.0),
    ('pick_side', {}, 1.0),
    ('pick_side', {'face': 'face0'}, 1.0),
    ('pick_pump', {'face': 'face1'}, 1.0),
    ('pick_pump', {}, 0.0),
    ('pick_pump', {}, 1.5),
])
def test_invalid_requests_are_refused(rig, action, args, scale):
    submission = rig.engine.submit(action, args, Policy.REJECT, scale)
    assert not submission.accepted and submission.reason == REASON_INVALID


def _with_waiter():
    actuators = yaml.safe_load((CONFIG / 'actuators.yaml').read_text())
    actions = yaml.safe_load((CONFIG / 'actions.yaml').read_text())
    actions = copy.deepcopy(actions)
    actions['actions']['waiter'] = {
        'steps': [{'wait_event': {'name': 'clear_to_move', 'timeout_s': 1.0}}], 'on_fail': 'none'}
    return Config.from_data(actuators, actions)


def test_wait_event_sees_another_jobs_event():
    rig = Rig(_with_waiter())
    rig.grip_box('face1')
    waiter = rig.submit('waiter')
    rig.submit('pick_side', face='face1')
    assert rig.finish(waiter).success


def test_wait_event_times_out_and_ignores_older_events():
    rig = Rig(_with_waiter())
    rig.grip_box('face1')
    assert rig.finish(rig.submit('pick_side', face='face1')).success
    result = rig.finish(rig.submit('waiter'))
    assert (result.outcome, result.reason) == (FAILED, REASON_TIMEOUT)


def test_every_action_runs_on_the_mock():
    config = Config.load(CONFIG / 'actuators.yaml', CONFIG / 'actions.yaml')
    for action in config.actions.values():
        for combo in action.combinations():
            rig = Rig(config)
            if action.name == 'pick_side':
                rig.grip_box(combo['face'])
            result = rig.finish(rig.submit(action.name, **combo))
            assert result.outcome == SUCCEEDED, f'{action.name} {combo}: {result.message}'


def test_action_run_cli(capsys):
    assert run_main(['pick_side', 'face:=face1', '--mock']) == 0
    assert 'SUCCEEDED' in capsys.readouterr().out
    assert run_main(['pick_side', 'face:=face2', '--mock', '--mock-grip', 'empty']) == 1
    assert 'FAILED (empty)' in capsys.readouterr().out
    assert run_main(['pick_side', 'face:=face1', '--mock', '--repeat', '3']) == 0
    assert '3/3 succeeded' in capsys.readouterr().out
    assert run_main(['nope', '--mock']) == 1


def test_action_args_parser():
    assert parse_action_args(['face:=face1', 'slot=2']) == {'face': 'face1', 'slot': '2'}
    with pytest.raises(ValueError):
        parse_action_args(['face'])
