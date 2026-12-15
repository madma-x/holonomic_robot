"""Asynchronous actuator action engine. No ROS imports.

Every action run is a job. Jobs overlap freely unless they share an actuator,
then the caller's policy decides (reject, queue, preempt). The engine is driven
by `tick()`, so it runs the same on real hardware and on a simulated clock.

Failure rules:
* A failed step stops its sequence and cancels its parallel siblings.
* In a `best_effort` action (and in every cleanup) parallel branches are
  independent: one failed branch does not stop the others. A sequence still
  stops at its failure, because later steps may rely on it being done.
* A failed or cancelled job runs its `on_fail` cleanup. A preempted job does
  not, because another job now owns its actuators. A safety cut runs nothing.
"""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import enum
import math
import threading
from typing import Callable, Optional, Protocol

from runtime_actuators.config import (
    Actuator, Check, Config, ConfigError, Emit, Move, Parallel, Pump, Wait, WaitEvent, resources,
)

SUCCEEDED, FAILED, CANCELLED = 'succeeded', 'failed', 'cancelled'
PREEMPTED, SAFETY, REJECTED = 'preempted', 'safety', 'rejected'

REASON_OK, REASON_EMPTY, REASON_MISALIGNED = 'ok', 'empty', 'misaligned'
REASON_BLOCKED, REASON_HARDWARE, REASON_TIMEOUT = 'blocked', 'hardware', 'timeout'
REASON_CONFLICT, REASON_INVALID, REASON_NOT_READY = 'conflict', 'invalid', 'not_ready'
REASON_MATCH_OVER = 'match_over'

STATE_READY, STATE_SAFETY_OFF, STATE_RECOVERING = 'ready', 'safety_off', 'recovering'

_RUNNING, _OK, _FAIL = 0, 1, 2
_FRESH_SAMPLE_TIMEOUT_S = 0.25
_SETTLE_DEG = 0.2               # between two samples: the servo has stopped moving
_SETTLE_TIMEOUT_S = 1.0
_MAX_RESULTS = 256
_NAN = math.nan


class Policy(enum.IntEnum):
    REJECT = 0
    QUEUE = 1
    PREEMPT = 2


@dataclass(frozen=True)
class Reading:
    position_deg: Optional[float]
    current_ma: Optional[float]
    seq: int            # changes with every new hardware sample


@dataclass(frozen=True)
class OpResult:
    success: bool
    reason: str = REASON_OK
    message: str = 'OK'
    reached_deg: float = _NAN


class Backend(Protocol):
    def begin_move(self, actuator: Actuator, target_deg: float, speed_scale: float, now: float): ...
    def poll_move(self, op, now: float) -> Optional[OpResult]: ...
    def cancel_move(self, op) -> None: ...
    def set_pump(self, actuator: Actuator, enable: bool) -> tuple[bool, str]: ...
    def read(self, actuator: Actuator) -> Optional[Reading]: ...
    def not_ready(self) -> list[str]: ...


@dataclass(frozen=True)
class EngineEvent:
    t: float
    job_id: int
    action: str
    kind: str       # job_queued, job_started, step_started, step_done, step_failed,
                    # event, cleanup, job_done, engine
    step: str = ''
    actuator: str = ''
    target_deg: float = _NAN
    reached_deg: float = _NAN
    current_ma: float = _NAN
    duration_s: float = _NAN
    message: str = ''


@dataclass(frozen=True)
class Submission:
    accepted: bool
    job_id: int = 0
    reason: str = REASON_OK
    message: str = ''


@dataclass(frozen=True)
class JobResult:
    job_id: int
    action: str
    args: dict
    outcome: str
    reason: str
    message: str
    failed_step: str
    duration_s: float
    events: tuple[str, ...]
    cleanup_ok: bool

    @property
    def success(self) -> bool:
        return self.outcome == SUCCEEDED


@dataclass(frozen=True)
class _Failure:
    reason: str
    message: str
    step: str


def describe(step) -> str:
    if isinstance(step, Move):
        return f'move {step.actuator} -> {step.pose} ({step.target_deg:.1f} deg)'
    if isinstance(step, Pump):
        return f'pump {step.actuator} {"on" if step.enable else "off"}'
    if isinstance(step, Wait):
        return f'wait {step.seconds:g} s'
    if isinstance(step, Emit):
        return f'event {step.name}'
    if isinstance(step, WaitEvent):
        return f'wait_event {step.name}'
    if isinstance(step, Check):
        return f'check {", ".join(step.actuators)}'
    return 'parallel'


class _Sequence:
    def __init__(self, job: '_Job', steps, path: str):
        self.job, self.steps, self.path = job, tuple(steps), path
        self.index = 0
        self.child = None

    def tick(self, now: float) -> int:
        while self.index < len(self.steps):
            if self.child is None:
                self.child = _build(self.job, self.steps[self.index], f'{self.path}.{self.index}')
            status = self.child.tick(now)
            if status != _OK:
                return status
            self.child = None
            self.index += 1
        return _OK

    def cancel(self) -> None:
        if self.child is not None:
            self.child.cancel()


class _Parallel:
    def __init__(self, job: '_Job', step: Parallel, path: str):
        self.job = job
        self.children = [_Sequence(job, branch, f'{path}.{i}') for i, branch in enumerate(step.branches)]
        self.status = [_RUNNING] * len(self.children)

    def tick(self, now: float) -> int:
        for i, child in enumerate(self.children):
            if self.status[i] == _RUNNING:
                self.status[i] = child.tick(now)
        if _FAIL in self.status and not self.job.best_effort:
            self.cancel()
            return _FAIL
        if _RUNNING in self.status:
            return _RUNNING
        return _FAIL if _FAIL in self.status else _OK

    def cancel(self) -> None:
        for i, child in enumerate(self.children):
            if self.status[i] == _RUNNING:
                child.cancel()
                self.status[i] = _FAIL


class _Leaf:
    actuator = ''

    def __init__(self, job: '_Job', step, path: str):
        self.job, self.step, self.path = job, step, path
        self.label = describe(step)
        self.t0: Optional[float] = None

    @property
    def engine(self) -> 'ActionEngine':
        return self.job.engine

    def begin(self, now: float, target_deg: float = _NAN) -> None:
        self.t0 = now
        self.job.active.append(self.label)
        self.engine._event(self.job, 'step_started', step=self.label, actuator=self.actuator,
                           target_deg=target_deg)

    def _leave(self) -> None:
        if self.label in self.job.active:
            self.job.active.remove(self.label)

    def done(self, now: float, **fields) -> int:
        self._leave()
        self.engine._event(self.job, 'step_done', step=self.label, actuator=self.actuator,
                           duration_s=now - self.t0, **fields)
        return _OK

    def fail(self, now: float, reason: str, message: str, **fields) -> int:
        self._leave()
        self.job.failures.append(_Failure(reason, message, self.label))
        self.engine._event(self.job, 'step_failed', step=self.label, actuator=self.actuator,
                           duration_s=now - self.t0, message=f'{reason}: {message}', **fields)
        return _FAIL

    def tick(self, now: float) -> int:
        raise NotImplementedError

    def cancel(self) -> None:
        self._leave()


class _MoveStep(_Leaf):
    def __init__(self, job, step: Move, path):
        super().__init__(job, step, path)
        self.actuator = step.actuator
        self.op = None

    def tick(self, now):
        engine = self.engine
        if self.op is None:
            self.begin(now, self.step.target_deg)
            engine.targets[self.actuator] = self.step.target_deg
            self.op = engine.backend.begin_move(
                engine.config.actuators[self.actuator], self.step.target_deg,
                self.job.speed_scale, now)
        result = engine.backend.poll_move(self.op, now)
        if result is None:
            return _RUNNING
        fields = {'target_deg': self.step.target_deg, 'reached_deg': result.reached_deg}
        if result.success:
            return self.done(now, **fields)
        return self.fail(now, result.reason, result.message, **fields)

    def cancel(self):
        super().cancel()
        if self.op is not None:
            self.engine.backend.cancel_move(self.op)


class _PumpStep(_Leaf):
    def __init__(self, job, step: Pump, path):
        super().__init__(job, step, path)
        self.actuator = step.actuator
        self.until: Optional[float] = None

    def tick(self, now):
        if self.until is None:
            self.begin(now)
            actuator = self.engine.config.actuators[self.actuator]
            ok, message = self.engine.backend.set_pump(actuator, self.step.enable)
            if not ok:
                return self.fail(now, REASON_HARDWARE, message)
            self.until = now + (actuator.settle_on_s if self.step.enable else actuator.settle_off_s)
        return self.done(now) if now >= self.until else _RUNNING


class _WaitStep(_Leaf):
    def tick(self, now):
        if self.t0 is None:
            self.begin(now)
        return self.done(now) if now - self.t0 >= self.step.seconds else _RUNNING


class _EmitStep(_Leaf):
    def tick(self, now):
        self.engine._emit(self.job, self.step.name, now)
        return _OK


class _WaitEventStep(_Leaf):
    def tick(self, now):
        if self.t0 is None:
            self.begin(now)
        emitted = self.engine.event_order.get(self.step.name)
        if emitted is not None and emitted > self.job.start_order:
            return self.done(now)
        if now - self.t0 >= self.step.timeout_s:
            return self.fail(now, REASON_TIMEOUT, f'no `{self.step.name}` event')
        return _RUNNING


class _CheckStep(_Leaf):
    def __init__(self, job, step: Check, path):
        super().__init__(job, step, path)
        self.last: dict[str, Reading] = {}
        self.stable: dict[str, int] = {}
        self.settled: set[str] = set()
        self.hold_t0: Optional[float] = None
        self.samples: dict[str, list[Reading]] = {name: [] for name in step.actuators}

    def _sample(self) -> None:
        config = self.engine.config
        for name in self.step.actuators:
            reading = self.engine.backend.read(config.actuators[name])
            if reading is None:
                continue
            previous = self.last.get(name)
            if previous is None:
                self.last[name] = reading       # older than the check: only a reference
                continue
            if reading.seq == previous.seq:
                continue
            self.last[name] = reading
            if reading.position_deg is not None and previous.position_deg is not None \
                    and abs(reading.position_deg - previous.position_deg) <= _SETTLE_DEG:
                self.stable[name] = self.stable.get(name, 0) + 1
            else:
                self.stable[name] = 0
            # Two intervals: the first can be shorter than a full sample period.
            if self.stable[name] >= 2:
                self.settled.add(name)
            else:
                self.settled.discard(name)
            if self.hold_t0 is not None:
                self.samples[name].append(reading)

    def tick(self, now):
        if self.t0 is None:
            self.begin(now)
        self._sample()
        if self.hold_t0 is None:
            # A move ends inside its tolerance, the servo may still be closing:
            # judge the current only once it has stopped.
            if len(self.settled) == len(self.step.actuators) or now - self.t0 >= _SETTLE_TIMEOUT_S:
                self.hold_t0 = now
            return _RUNNING
        if now - self.hold_t0 < self.step.hold_s:
            return _RUNNING
        missing = [n for n, samples in self.samples.items() if not samples]
        if missing:
            if now - self.hold_t0 < self.step.hold_s + _FRESH_SAMPLE_TIMEOUT_S:
                return _RUNNING
            return self.fail(now, REASON_HARDWARE, f'no fresh feedback from {", ".join(missing)}')
        return self._classify(now)

    def _classify(self, now):
        config, targets = self.engine.config, self.engine.targets
        text = []
        loaded = []
        for name, samples in self.samples.items():
            actuator = config.actuators[name]
            if self.step.at_setpoint:
                if name not in targets:
                    return self.fail(now, REASON_HARDWARE, f'{name}: no target to compare')
                if any(s.position_deg is None
                       or abs(s.position_deg - targets[name]) > actuator.tolerance_deg for s in samples):
                    return self.fail(now, REASON_BLOCKED, f'{name}: not at setpoint')
            if self.step.min_current:
                if any(s.current_ma is None for s in samples):
                    return self.fail(now, REASON_HARDWARE, f'{name}: no current reading')
                low = min(s.current_ma for s in samples)
                loaded.append(low >= actuator.min_grip_current_ma)
                text.append(f'{name} {low:.0f}/{actuator.min_grip_current_ma:.0f} mA')
        if self.step.min_current and not all(loaded):
            reason = REASON_MISALIGNED if any(loaded) else REASON_EMPTY
            return self.fail(now, reason, ', '.join(text))
        return self.done(now, message=', '.join(text))


def _build(job: '_Job', step, path: str):
    if isinstance(step, Parallel):
        return _Parallel(job, step, path)
    runner = {Move: _MoveStep, Pump: _PumpStep, Wait: _WaitStep, Emit: _EmitStep,
              WaitEvent: _WaitEventStep, Check: _CheckStep}[type(step)]
    return runner(job, step, path)


class _Job:
    def __init__(self, engine, job_id, action, args, speed_scale, steps, cleanup, best_effort, on_done):
        self.engine, self.id, self.action, self.args = engine, job_id, action, args
        self.speed_scale, self.steps, self.cleanup = speed_scale, steps, cleanup
        self.best_effort, self.on_done = best_effort, on_done
        self.resources = resources(steps) | resources(cleanup)
        self.phase = 'queued'
        self.runner = None
        self.pending_outcome: Optional[str] = None
        self.failures: list[_Failure] = []
        self.events: list[str] = []
        self.active: list[str] = []
        self.last_event = ''
        self.t_start = 0.0
        self.start_order = 0
        self.cleanup_ok = True


class ActionEngine:
    """Thread-safe: every public method takes the engine lock."""

    def __init__(self, config: Config, backend: Backend, clock: Callable[[], float],
                 on_event: Optional[Callable[[EngineEvent], None]] = None, safe: bool = True,
                 recovery_timeout_s: float = 5.0, recovery_speed_scale: float = 0.5):
        if 'reset' not in config.actions:
            raise ValueError('actions.yaml needs a `reset` action')
        self.config, self.backend, self.clock, self.on_event = config, backend, clock, on_event
        self.recovery_timeout_s = recovery_timeout_s
        self.recovery_speed_scale = recovery_speed_scale
        self.state = STATE_READY if safe else STATE_SAFETY_OFF
        self.targets: dict[str, float] = {}
        self.event_order: dict[str, int] = {}   # name -> rank of its latest emission
        self._event_counter = 0
        self._lock = threading.RLock()
        self._next_id = 1
        self._running: dict[int, _Job] = {}
        self._queue: list[_Job] = []
        self._results: OrderedDict[int, JobResult] = OrderedDict()
        self._recovery_job: Optional[int] = None
        self._recovery_t0 = 0.0
        self.match_over = False

    # ---------------------------------------------------------- public API --

    def submit(self, action: str, args: Optional[dict] = None, policy: Policy = Policy.REJECT,
               speed_scale: float = 1.0,
               on_done: Optional[Callable[[JobResult], None]] = None) -> Submission:
        with self._lock:
            if self.match_over:
                return Submission(False, 0, REASON_MATCH_OVER,
                                  'the match is over: nothing moves until the match is reset')
            if self.state != STATE_READY:
                return Submission(False, 0, REASON_NOT_READY, f'engine is {self.state}')
            return self._submit(action, dict(args or {}), Policy(policy), speed_scale, on_done)

    def submit_steps(self, label: str, steps, speed_scale: float = 1.0,
                     on_done: Optional[Callable[[JobResult], None]] = None) -> Submission:
        """Run explicit steps that are not an action of actions.yaml (the self-test).

        No cleanup, conflict policy `reject`. Targets must already be inside limits."""
        with self._lock:
            if self.match_over:
                return Submission(False, 0, REASON_MATCH_OVER, 'the match is over')
            if self.state != STATE_READY:
                return Submission(False, 0, REASON_NOT_READY, f'engine is {self.state}')
            if not 0 < speed_scale <= 1:
                return Submission(False, 0, REASON_INVALID, 'speed_scale must be in (0, 1]')
            for step in steps:
                actuator = self.config.actuators.get(getattr(step, 'actuator', None))
                if isinstance(step, Move) and actuator is not None and actuator.max_deg > \
                        actuator.min_deg and not actuator.min_deg <= step.target_deg <= actuator.max_deg:
                    return Submission(False, 0, REASON_INVALID,
                                      f'{step.actuator}: {step.target_deg} deg outside its limits')
            return self._enqueue(label, {}, tuple(steps), (), False, Policy.REJECT, speed_scale,
                                 on_done)

    def cancel(self, job_id: int) -> bool:
        """Stop the job's hardware commands, then run its cleanup."""
        with self._lock:
            for job in self._queue:
                if job.id == job_id:
                    self._finish(job, CANCELLED)
                    return True
            job = self._running.get(job_id)
            if job is None:
                return False
            if job.phase == 'main':
                job.runner.cancel()
                job.active.clear()
                self._enter_cleanup(job, CANCELLED)
                self._promote()
            return True

    def tick(self) -> None:
        with self._lock:
            now = self.clock()
            if self.state == STATE_RECOVERING:
                self._tick_recovery(now)
            for job in list(self._running.values()):
                if job.id not in self._running:
                    continue
                status = job.runner.tick(now)
                if status == _RUNNING:
                    continue
                if job.phase == 'main':
                    if status == _OK:
                        self._finish(job, SUCCEEDED)
                    elif any(f.reason == SAFETY for f in job.failures):
                        self._finish(job, SAFETY)   # no power: a cleanup cannot run
                    else:
                        self._enter_cleanup(job, FAILED)
                else:
                    job.cleanup_ok = status == _OK
                    self._finish(job, job.pending_outcome)
            self._promote()

    def set_safety(self, safe: bool) -> None:
        """Safety off aborts everything. Safety back: wait for servos, then `reset`."""
        with self._lock:
            if not safe and self.state != STATE_SAFETY_OFF:
                self.state = STATE_SAFETY_OFF
                self._recovery_job = None
                self._engine_event('safety off: all jobs aborted')
                for job in [*self._running.values(), *self._queue]:
                    self._kill(job, SAFETY)
            elif safe and self.state == STATE_SAFETY_OFF:
                self.state = STATE_RECOVERING
                self._recovery_t0 = self.clock()
                self._recovery_job = None
                self._engine_event('safety on: waiting for actuators, then reset')

    def set_match_over(self, over: bool) -> None:
        """Match end (100 s): stop every job, no cleanup, refuse new ones until a reset.

        The pumps are also cut by game_state_manager on its own, so a stuck
        engine cannot keep them on."""
        with self._lock:
            if over == self.match_over:
                return
            self.match_over = over
            if not over:
                self._engine_event('match reset: jobs accepted again')
                return
            self._engine_event('match over: all jobs stopped, new jobs refused')
            self._recovery_job = None
            for job in [*self._running.values(), *self._queue]:
                job.failures.append(_Failure(REASON_MATCH_OVER, 'stopped at the end of the match',
                                             ' | '.join(job.active)))
                self._kill(job, CANCELLED)

    def result(self, job_id: int) -> Optional[JobResult]:
        with self._lock:
            return self._results.get(job_id)

    def status(self, job_id: int) -> tuple[str, str, float, str]:
        """(phase, active steps, elapsed s, last event) of a job."""
        with self._lock:
            job = self._running.get(job_id)
            if job is None:
                job = next((q for q in self._queue if q.id == job_id), None)
            if job is None:
                return 'done', '', 0.0, ''
            elapsed = self.clock() - job.t_start if job.phase != 'queued' else 0.0
            return job.phase, ' | '.join(job.active), elapsed, job.last_event

    def idle(self) -> bool:
        with self._lock:
            return not self._running and not self._queue

    # ------------------------------------------------------------ internal --

    def _submit(self, action, args, policy, speed_scale, on_done) -> Submission:
        definition = self.config.actions.get(action)
        if definition is None:
            return Submission(False, 0, REASON_INVALID, f'unknown action `{action}`')
        if not 0 < speed_scale <= 1:
            return Submission(False, 0, REASON_INVALID, 'speed_scale must be in (0, 1]')
        try:
            steps = self.config.expand(action, **args)
            cleanup = ()
            if definition.on_fail != 'none':
                target = self.config.actions[definition.on_fail]
                cleanup = self.config.expand(target.name, **{k: args[k] for k in target.args})
        except (ConfigError, TypeError, KeyError) as exc:
            return Submission(False, 0, REASON_INVALID, str(exc))
        return self._enqueue(action, args, steps, cleanup, definition.best_effort, policy,
                             speed_scale, on_done)

    def _enqueue(self, action, args, steps, cleanup, best_effort, policy, speed_scale,
                 on_done) -> Submission:
        job = _Job(self, self._next_id, action, {k: str(v) for k, v in args.items()}, speed_scale,
                   steps, cleanup, best_effort, on_done)
        running = [j for j in self._running.values() if j.resources & job.resources]
        queued = [j for j in self._queue if j.resources & job.resources]
        if policy == Policy.REJECT and (running or queued):
            names = ', '.join(f'{j.action} (job {j.id})' for j in [*running, *queued])
            return Submission(False, 0, REASON_CONFLICT, f'actuators in use by {names}')
        if policy == Policy.PREEMPT:
            for other in [*running, *queued]:
                self._kill(other, PREEMPTED)
        self._next_id += 1
        self._queue.append(job)
        self._event(job, 'job_queued')
        self._promote()
        return Submission(True, job.id)

    def _locked(self) -> set[str]:
        locked: set[str] = set()
        for job in self._running.values():
            locked |= job.resources
        return locked

    def _promote(self) -> None:
        """Start queued jobs in order: a job never overtakes an earlier conflicting one."""
        locked = self._locked()
        waiting: set[str] = set()
        remaining = []
        for job in self._queue:
            if job.resources & (locked | waiting):
                waiting |= job.resources
                remaining.append(job)
            else:
                locked |= job.resources
                self._start(job)
        self._queue = remaining

    def _start(self, job: _Job) -> None:
        job.phase = 'main'
        job.t_start = self.clock()
        job.start_order = self._event_counter
        job.runner = _Sequence(job, job.steps, 'step')
        self._running[job.id] = job
        args = ' '.join(f'{k}={v}' for k, v in job.args.items())
        self._event(job, 'job_started', message=args)

    def _enter_cleanup(self, job: _Job, outcome: str) -> None:
        if not job.cleanup:
            self._finish(job, outcome)
            return
        job.phase = 'cleanup'
        job.pending_outcome = outcome
        job.best_effort = True
        job.runner = _Sequence(job, job.cleanup, 'cleanup')
        self._event(job, 'cleanup', step=self.config.actions[job.action].on_fail)

    def _kill(self, job: _Job, outcome: str) -> None:
        if job.runner is not None:
            job.runner.cancel()
        job.active.clear()
        self._finish(job, outcome)

    def _finish(self, job: _Job, outcome: str) -> None:
        self._running.pop(job.id, None)
        if job in self._queue:
            self._queue.remove(job)
        first = job.failures[0] if job.failures else None
        if outcome == SUCCEEDED:
            reason, message = REASON_OK, 'OK'
        elif first is not None:
            reason, message = first.reason, '; '.join(f.message for f in job.failures)
        else:
            reason, message = outcome, outcome
        duration = self.clock() - job.t_start if job.phase != 'queued' else 0.0
        result = JobResult(job.id, job.action, job.args, outcome, reason, message,
                           first.step if first else '', duration, tuple(job.events), job.cleanup_ok)
        self._results[job.id] = result
        while len(self._results) > _MAX_RESULTS:
            self._results.popitem(last=False)
        job.phase = 'done'
        self._event(job, 'job_done', duration_s=duration, message=f'{outcome} ({reason})')
        if job.on_done is not None:
            job.on_done(result)

    def _tick_recovery(self, now: float) -> None:
        if self._recovery_job is not None:
            return
        missing = self.backend.not_ready()
        if missing and now - self._recovery_t0 < self.recovery_timeout_s:
            return
        if missing:
            self._engine_event(f'reset without: {", ".join(missing)}')
        submission = self._submit('reset', {}, Policy.PREEMPT, self.recovery_speed_scale,
                                  self._recovery_done)
        if submission.accepted:
            if self.state == STATE_RECOVERING and self.result(submission.job_id) is None:
                self._recovery_job = submission.job_id
        else:
            self.state = STATE_READY
            self._engine_event(f'reset refused: {submission.message}')

    def _recovery_done(self, result: JobResult) -> None:
        if self.state != STATE_RECOVERING:
            return
        self._recovery_job = None
        self.state = STATE_READY
        text = 'all actuators stowed' if result.success else f'reset incomplete: {result.message}'
        self._engine_event(text)

    def _emit(self, job: _Job, name: str, _now: float) -> None:
        self._event_counter += 1
        self.event_order[name] = self._event_counter
        job.events.append(name)
        job.last_event = name
        self._event(job, 'event', step=name)

    def _engine_event(self, message: str) -> None:
        if self.on_event is not None:
            self.on_event(EngineEvent(self.clock(), 0, '', 'engine', message=message))

    def _event(self, job: _Job, kind: str, **fields) -> None:
        if self.on_event is not None:
            self.on_event(EngineEvent(self.clock(), job.id, job.action, kind, **fields))
