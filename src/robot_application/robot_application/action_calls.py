"""Blocking calls to the action engine and Nav2 from a worker thread.

The node must be spun by a MultiThreadedExecutor in another thread: these
helpers wait on futures with threading events, never on the executor.
"""

from dataclasses import dataclass, field
import threading
import time
from typing import Optional

from action_msgs.msg import GoalStatus

from robot_actuators.action import RunAction

REJECT, QUEUE, PREEMPT = RunAction.Goal.REJECT, RunAction.Goal.QUEUE, RunAction.Goal.PREEMPT


@dataclass
class CallResult:
    success: bool
    outcome: str              # engine outcome, or no_server | not_accepted | timeout
    reason: str = ''
    message: str = ''
    duration_s: float = 0.0
    events: list = field(default_factory=list)
    failed_step: str = ''


def _wait(future, timeout_s: float) -> bool:
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    return done.wait(max(0.0, timeout_s))


def _wait_or_cancel(future, timeout_s: float, cancel) -> bool:
    """Like _wait, but returns early when the `cancel` threading.Event is set."""
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    end = time.monotonic() + max(0.0, timeout_s)
    while not done.wait(0.05):
        if (cancel is not None and cancel.is_set()) or time.monotonic() >= end:
            return done.is_set()
    return True


def run_action(client, action: str, args: Optional[dict] = None, policy: int = REJECT,
               speed_scale: float = 1.0, timeout_s: float = 30.0,
               server_wait_s: float = 2.0, cancel=None) -> CallResult:
    """Run one action on the engine. Past `timeout_s`, or when the `cancel`
    threading.Event is set, the job is cancelled."""
    t0 = time.monotonic()
    if not client.wait_for_server(timeout_sec=server_wait_s):
        return CallResult(False, 'no_server', message='run_action server not available')
    goal = RunAction.Goal(action=action, args=[f'{k}={v}' for k, v in (args or {}).items()],
                          policy=policy, speed_scale=float(speed_scale))
    send = client.send_goal_async(goal)
    if not _wait(send, 2.0) or send.result() is None or not send.result().accepted:
        return CallResult(False, 'not_accepted', message='goal not accepted')
    handle = send.result()
    result_future = handle.get_result_async()
    remaining = timeout_s - (time.monotonic() - t0)
    if not _wait_or_cancel(result_future, remaining, cancel):
        _wait(handle.cancel_goal_async(), 1.0)
        if not _wait(result_future, 2.0):
            return CallResult(False, 'timeout', message=f'no result after {timeout_s:.1f} s',
                              duration_s=time.monotonic() - t0)
    wrapped = result_future.result()
    r = wrapped.result
    outcome = r.outcome or ('timeout' if wrapped.status == GoalStatus.STATUS_CANCELED else 'unknown')
    return CallResult(bool(r.success), outcome, r.reason, r.message, float(r.duration_s),
                      list(r.events), r.failed_step)
