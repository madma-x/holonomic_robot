"""action_run: run one action and print its timeline.

  action_run.py pick_side face:=face1 --mock                  dry run, no ROS
  action_run.py pick_side face:=face1 --mock --mock-grip empty
  action_run.py pick_side face:=face1 --slow 0.3              real, 30 % speed
  action_run.py pick_side face:=face1 --repeat 20             reliability run

Live runs need action_engine_node. Ctrl-C cancels the action and runs its cleanup.
"""

from __future__ import annotations

import argparse
from collections import Counter
import math
import os
from pathlib import Path
import sys

from runtime_actuators.backends import MockBackend
from runtime_actuators.check import _default_config_dir
from runtime_actuators.config import Config, ConfigError
from runtime_actuators.engine import ActionEngine, Policy
from runtime_actuators.mock_drivers import MockDrivers

_POLICIES = {'reject': Policy.REJECT, 'queue': Policy.QUEUE, 'preempt': Policy.PREEMPT}
_MOCK_DT = 0.005
_MOCK_MAX_S = 120.0
_PRINTED = {'step_done', 'step_failed', 'event', 'cleanup', 'job_done', 'engine'}


def parse_action_args(items: list[str]) -> dict[str, str]:
    """Accept both `face:=face1` and `face=face1`."""
    parsed = {}
    for item in items:
        key, separator, value = item.replace(':=', '=', 1).partition('=')
        if not separator or not key or not value:
            raise ValueError(f'bad argument `{item}`, expected name:=value')
        parsed[key] = value
    return parsed


def format_event(t: float, event) -> str | None:
    if event.kind not in _PRINTED:
        return None
    extra = []
    if not math.isnan(event.reached_deg):
        extra.append(f'reached {event.reached_deg:.1f}')
    if not math.isnan(event.duration_s):
        extra.append(f'{event.duration_s:.3f} s')
    if event.message:
        extra.append(event.message)
    tail = f'  [{", ".join(extra)}]' if extra else ''
    label = event.step or event.action
    return f'{t:7.3f}  {event.kind:<11} {label}{tail}'


def summarize(results: list) -> int:
    if not results:
        return 1
    good = [r for r in results if r.success]
    durations = [r.duration_s for r in good]
    if len(results) == 1:
        result = results[0]
        print(f'{result.outcome.upper()} ({result.reason}) in {result.duration_s:.3f} s'
              + ('' if result.success else f': {result.message}'))
    else:
        print(f'{len(good)}/{len(results)} succeeded')
        if durations:
            print(f'time: mean {sum(durations) / len(durations):.3f} s, '
                  f'min {min(durations):.3f} s, max {max(durations):.3f} s')
        failures = Counter(r.reason for r in results if not r.success)
        if failures:
            print('failures: ' + ', '.join(f'{k} x{v}' for k, v in sorted(failures.items())))
    return 0 if len(good) == len(results) else 1


def _apply_mock_grip(config: Config, drivers: MockDrivers, mode: str) -> None:
    for name, actuator in config.actuators.items():
        if actuator.min_grip_current_ma is None or 'grip' not in actuator.poses:
            continue
        grip, stow = actuator.poses['grip'], actuator.poses['stow']
        current = actuator.min_grip_current_ma * 1.5
        if mode == 'ok' or (mode == 'misaligned' and name.endswith('_a')):
            drivers[name].set_contact(grip, current)
        elif mode == 'blocked' and name.endswith('_a'):
            drivers[name].set_contact((grip + stow) / 2.0, current * 2.0)


def _run_mock(args, config: Config, action_args: dict) -> list:
    drivers = MockDrivers(config, start_at_stow=True)
    _apply_mock_grip(config, drivers, args.mock_grip)
    verbose = args.repeat == 1
    start = [0.0]

    def on_event(event):
        line = format_event(event.t - start[0], event)
        if verbose and line is not None:
            print(line)

    engine = ActionEngine(config, MockBackend(config, drivers), lambda: drivers.clock.now,
                          on_event=on_event)

    def run(action, run_args):
        submission = engine.submit(action, run_args, _POLICIES[args.policy], args.slow)
        if not submission.accepted:
            raise ValueError(submission.message)
        limit = drivers.clock.now + _MOCK_MAX_S
        while engine.result(submission.job_id) is None and drivers.clock.now < limit:
            drivers.advance(_MOCK_DT)
            engine.tick()
        return engine.result(submission.job_id)

    results = []
    for index in range(args.repeat):
        if index and not args.no_reset:
            run('reset', {})
        start[0] = drivers.clock.now
        results.append(run(args.action, action_args))
    return results


def _run_live(args, action_args: dict) -> list:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from robot_actuators.action import RunAction
    from robot_actuators.msg import ActuatorEvent

    # args=[]: `face:=face1` is an action argument, not a ROS remapping
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(f'action_run_{os.getpid()}')
    events: list = []
    node.create_subscription(ActuatorEvent, '/actuators/events', events.append,
                             QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE))
    client = ActionClient(node, RunAction, 'run_action')

    def spin_for(seconds):
        end = node.get_clock().now().nanoseconds + int(seconds * 1e9)
        while node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def run(action, run_args):
        goal = RunAction.Goal(action=action, args=[f'{k}={v}' for k, v in run_args.items()],
                              policy=int(_POLICIES[args.policy]), speed_scale=float(args.slow))
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=5.0)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError('goal not accepted by action_engine_node')
        handle = sent.result()
        outcome = handle.get_result_async()
        try:
            while not outcome.done():
                rclpy.spin_once(node, timeout_sec=0.02)
        except KeyboardInterrupt:
            print('\ncancelling...', flush=True)
            handle.cancel_goal_async()
            while not outcome.done():
                rclpy.spin_once(node, timeout_sec=0.02)
        spin_for(0.15)      # let the last events arrive
        return outcome.result().result

    def print_timeline(job_id):
        mine = [e for e in events if e.job_id == job_id]
        if not mine:
            return
        t0 = mine[0].stamp.sec + mine[0].stamp.nanosec * 1e-9
        for event in mine:
            line = format_event(event.stamp.sec + event.stamp.nanosec * 1e-9 - t0, event)
            if line is not None:
                print(line)

    results = []
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('run_action is not available, is action_engine_node running?')
        spin_for(0.3)       # let the event subscription connect
        for index in range(args.repeat):
            if index and not args.no_reset:
                run('reset', {})
            result = run(args.action, action_args)
            if args.repeat == 1:
                print_timeline(result.job_id)
            results.append(result)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return results


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('action')
    parser.add_argument('args', nargs='*', help='action arguments, e.g. face:=face1')
    parser.add_argument('--mock', action='store_true', help='simulated dry run, no ROS')
    parser.add_argument('--mock-grip', choices=['ok', 'empty', 'misaligned', 'blocked'], default='ok')
    parser.add_argument('--slow', type=float, default=1.0, help='speed scale in (0, 1]')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--no-reset', action='store_true', help='no reset between repeats')
    parser.add_argument('--policy', choices=sorted(_POLICIES), default='reject')
    parser.add_argument('--actuators', type=Path)
    parser.add_argument('--actions', type=Path)
    args = parser.parse_args(argv)
    if not 0 < args.slow <= 1:
        parser.error('--slow must be in (0, 1]')
    if args.repeat < 1:
        parser.error('--repeat must be at least 1')

    try:
        action_args = parse_action_args(args.args)
        if args.mock:
            config_dir = _default_config_dir()
            config = Config.load(args.actuators or config_dir / 'actuators.yaml',
                                 args.actions or config_dir / 'actions.yaml')
            results = _run_mock(args, config, action_args)
        else:
            results = _run_live(args, action_args)
    except (ConfigError, ValueError, RuntimeError) as exc:
        print(f'ERROR: {exc}')
        return 1
    return summarize(results)


if __name__ == '__main__':
    sys.exit(main())
