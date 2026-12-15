"""test_match: run a half-table test scenario with the real driving and action stack.

    ros2 run robot_application test_match.py <scenario.yaml|name> [--repeat N] [--step]
         [--no-match] [--list]

Drives with Nav2 like the strategy (NavigateToPose to the pre-pose, then a
straight FollowPath in), runs actions on the action engine (run_action), and
checks each result against the scenario's `expect`. With `match: true` it
starts the match clock first, so match_recorder makes a match folder tagged
with the scenario name, and it stops the match at the end of each run.

Prints a pass/fail line per step, then success rates and timings per step over
all runs. The report is saved as test_report.json in the match folder (or in
~/matches/test_reports/ without one). Every step is also on /test_match/events.
"""

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import Path as PathMsg
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
import tf2_ros

from robot_actuators.action import RunAction
from robot_application.action_calls import PREEMPT, QUEUE, REJECT, run_action
from robot_application.scenario import (
    ScenarioError, drive_target, expect_ok, load_scenario, off_table_m, summarize, wrap,
)

POS_TOL_M, YAW_TOL_RAD = 0.03, math.radians(5.0)
_POLICIES = {'reject': REJECT, 'queue': QUEUE, 'preempt': PREEMPT}
_EVENTS_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


def scenario_dir() -> Path:
    return Path(get_package_share_directory('robot_application')) / 'config' / 'test_matches'


def find_scenario(name: str) -> Path:
    p = Path(name)
    if p.is_file():
        return p
    for candidate in (scenario_dir() / name, scenario_dir() / f'{name}.yaml'):
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f'no scenario {name} (see --list)')


def _quat_z(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _wait(future, timeout_s):
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    return done.wait(max(0.0, timeout_s))


class TestMatchNode(Node):
    def __init__(self, follow_controller='FollowPath'):
        super().__init__(f'test_match_{os.getpid()}')
        group = ReentrantCallbackGroup()
        self.run_client = ActionClient(self, RunAction, 'run_action', callback_group=group)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose', callback_group=group)
        self.follow = ActionClient(self, FollowPath, '/follow_path', callback_group=group)
        self.start_client = self.create_client(Trigger, '/game/start_match', callback_group=group)
        self.stop_client = self.create_client(Trigger, '/game/stop_match', callback_group=group)
        self.recorder_params = self.create_client(SetParameters, '/match_recorder/set_parameters',
                                                  callback_group=group)
        self.events = self.create_publisher(String, '/test_match/events', _EVENTS_QOS)
        self.create_subscription(String, '/match_recorder/status', self._on_recorder,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=group)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.follow_controller = follow_controller
        self.recorder_folder = ''

    def _on_recorder(self, msg):
        try:
            self.recorder_folder = json.loads(msg.data).get('folder', '') or ''
        except ValueError:
            pass

    def publish(self, data: dict):
        self.events.publish(String(data=json.dumps(data)))

    # ------------------------------------------------------------ pose --

    def pose(self, timeout_s=1.0):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time(),
                                                timeout=Duration(seconds=timeout_s))
        except Exception:  # noqa: BLE001
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def _pose_error(self, target):
        pose = self.pose()
        if pose is None:
            return None
        return (math.hypot(pose[0] - target[0], pose[1] - target[1]),
                abs(wrap(pose[2] - target[2])))

    # ----------------------------------------------------------- moves --

    def navigate(self, x, y, yaw, timeout_s=30.0):
        if not self.nav.wait_for_server(timeout_sec=2.0):
            return False, 'navigate_to_pose not available'
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = _quat_z(yaw)
        return self._run_nav_goal(self.nav, goal, timeout_s)

    def follow_line(self, x, y, yaw, timeout_s=15.0):
        if not self.follow.wait_for_server(timeout_sec=2.0):
            return False, 'follow_path not available'
        start = self.pose()
        if start is None:
            return False, 'no robot pose (map -> base_footprint)'
        d = math.hypot(x - start[0], y - start[1])
        n = max(1, int(math.ceil(d / 0.05)))
        path = PathMsg()
        path.header.frame_id = 'map'
        path.header.stamp = TimeMsg()     # zero = latest TF: works with sim time and wall time
        qz, qw = _quat_z(yaw)
        for i in range(n + 1):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = start[0] + (x - start[0]) * i / n
            ps.pose.position.y = start[1] + (y - start[1]) * i / n
            ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
            path.poses.append(ps)
        goal = FollowPath.Goal(path=path, controller_id=self.follow_controller)
        ok, message = self._run_nav_goal(self.follow, goal, timeout_s)
        err = self._pose_error((x, y, yaw))
        if err is None:
            return False, 'no robot pose after the move'
        detail = f'off by {err[0] * 1000:.0f} mm, {math.degrees(err[1]):.1f} deg'
        if err[0] > POS_TOL_M or err[1] > YAW_TOL_RAD:
            return False, f'{message}; target missed: {detail}'
        return True, detail

    def _run_nav_goal(self, client, goal, timeout_s):
        send = client.send_goal_async(goal)
        if not _wait(send, 3.0) or send.result() is None or not send.result().accepted:
            return False, 'goal refused'
        handle = send.result()
        result = handle.get_result_async()
        if not _wait(result, timeout_s):
            _wait(handle.cancel_goal_async(), 1.0)
            return False, f'timeout after {timeout_s:.0f} s'
        status = result.result().status
        return status == 4, 'reached' if status == 4 else f'Nav2 status {status}'

    # ----------------------------------------------------------- match --

    def call(self, client, timeout_s=2.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            return None
        future = client.call_async(Trigger.Request())
        return future.result() if _wait(future, timeout_s) else None

    def tag_recording(self, scenario_name):
        if not self.recorder_params.wait_for_service(timeout_sec=0.5):
            return
        value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=scenario_name)
        _wait(self.recorder_params.call_async(
            SetParameters.Request(parameters=[Parameter(name='scenario', value=value)])), 1.0)


class Runner:
    def __init__(self, node: TestMatchNode, scenario, field_, step_mode=False, interactive=True):
        self.node, self.scenario, self.field = node, scenario, field_
        self.step_mode, self.interactive = step_mode, interactive
        self.cancelled = False

    def _say(self, text):
        print(text, flush=True)

    def _confirm(self, prompt):
        if not self.interactive:
            return True
        try:
            input(prompt)
            return True
        except (EOFError, KeyboardInterrupt):
            self.cancelled = True
            return False

    def run_once(self, run_index):
        node, sc = self.node, self.scenario
        results = []
        if sc.match:
            node.tag_recording(sc.name)
            reply = node.call(node.start_client)
            self._say(f'match start: {reply.message if reply else "no /game/start_match service"}')
            time.sleep(0.5)
        t_run = time.monotonic()
        for step in sc.steps:
            if self.cancelled:
                break
            if self.step_mode and not self._confirm(f'  [{step.index}] {step.label} - Enter to run '):
                break
            node.publish({'kind': 'step_start', 'scenario': sc.name, 'run': run_index,
                          'index': step.index, 'label': step.label})
            t0 = time.monotonic()
            ok, detail = self._execute(step)
            duration = time.monotonic() - t0
            row = {'index': step.index, 'label': step.label, 'ok': ok,
                   'duration_s': round(duration, 3), 'detail': detail}
            results.append(row)
            node.publish({'kind': 'step_end', 'scenario': sc.name, 'run': run_index, **row})
            mark = 'PASS' if ok else 'FAIL'
            self._say(f'  [{step.index:2d}] {mark} {duration:6.2f} s  {step.label}  ({detail})')
            if not ok and sc.stop_on_fail:
                break
        if sc.match:
            reply = node.call(node.stop_client)
            self._say(f'match stop: {reply.message if reply else "no /game/stop_match service"}')
        passed = all(r['ok'] for r in results) and len(results) == len(sc.steps)
        self._say(f'run {run_index}: {"PASSED" if passed else "FAILED"} in '
                  f'{time.monotonic() - t_run:.1f} s')
        return results, passed

    def _execute(self, step):
        node = self.node
        if step.kind == 'wait':
            time.sleep(step.data['seconds'])
            return True, 'waited'
        if step.kind == 'pause':
            if not self.interactive:
                return True, 'skipped (not interactive)'
            return (self._confirm(f'  PAUSE: {step.data["message"]} - Enter to continue '),
                    'confirmed')
        if step.kind == 'goto':
            t = step.target
            if t.navigate_only:
                return node.navigate(t.x, t.y, t.yaw)
            if math.hypot(t.pre_x - t.x, t.pre_y - t.y) > 1e-6:
                ok, msg = node.navigate(t.pre_x, t.pre_y, t.yaw)
                if not ok:
                    return False, f'pre-pose: {msg}'
            return node.follow_line(t.x, t.y, t.yaw)
        if step.kind == 'drive':
            pose = node.pose()
            if pose is None:
                return False, 'no robot pose'
            x, y, yaw = drive_target(pose, step.data['forward'], step.data['lateral'],
                                     step.data['face'])
            out = off_table_m(x, y, yaw, self.field)
            if out > 0:
                return False, f'refused: would end {out * 1000:.0f} mm off the table'
            return node.follow_line(x, y, yaw)
        d = step.data
        r = run_action(node.run_client, d['name'], d['args'], _POLICIES[d['policy']],
                       d['speed_scale'], d['timeout_s'])
        expected = d['outcome'] + (f'/{d["reason"]}' if d['reason'] else '')
        detail = f'{r.outcome}/{r.reason} in {r.duration_s:.2f} s, expected {expected}'
        if r.message and r.message != 'OK':
            detail += f': {r.message}'
        return expect_ok(step, r.outcome, r.reason), detail


def save_report(node, scenario, runs, passed_runs, summary):
    folder = Path(node.recorder_folder) if node.recorder_folder else None
    if folder is None or not folder.is_dir():
        folder = Path.home() / 'matches' / 'test_reports'
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'{datetime.now():%Y-%m-%d_%H-%M-%S}_{scenario.name}.json'
    else:
        path = folder / 'test_report.json'
    data = {'scenario': scenario.name, 'runs': len(runs), 'passed_runs': passed_runs,
            'summary': summary, 'details': runs, 'source': scenario.source}
    path.write_text(json.dumps(data, indent=2))
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('scenario', nargs='?')
    parser.add_argument('--repeat', type=int, default=None)
    parser.add_argument('--step', action='store_true', help='wait for Enter before each step')
    parser.add_argument('--no-match', action='store_true', help='do not start the match clock')
    parser.add_argument('--yes', action='store_true', help='skip pauses (no keyboard)')
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--check', action='store_true', help='only validate the scenario')
    parser.add_argument('--follow-controller', default='FollowPath')
    args = parser.parse_args(argv)

    if args.list or not args.scenario:
        for p in sorted(scenario_dir().glob('*.yaml')):
            print(p.stem)
        return 0
    from table_sim.field import Field, default_field_file
    field_ = Field(default_field_file())
    try:
        scenario = load_scenario(find_scenario(args.scenario), field_)
    except (ScenarioError, FileNotFoundError) as exc:
        print(f'scenario error: {exc}', file=sys.stderr)
        return 2
    if args.repeat:
        scenario.repeat = args.repeat
    if args.no_match:
        scenario.match = False
    print(f'scenario {scenario.name}: {len(scenario.steps)} steps, {scenario.repeat} run(s), '
          f'team {scenario.team}, wall x = {scenario.wall_x}')
    for step in scenario.steps:
        print(f'  [{step.index:2d}] {step.label}')
    if args.check:
        return 0

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = TestMatchNode(args.follow_controller)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    runner = Runner(node, scenario, field_, step_mode=args.step,
                    interactive=sys.stdin.isatty() and not args.yes)
    runs, passed_runs = [], 0
    try:
        time.sleep(1.0)     # TF and latched topics
        for i in range(1, scenario.repeat + 1):
            print(f'--- run {i}/{scenario.repeat}')
            results, passed = runner.run_once(i)
            runs.append(results)
            passed_runs += int(passed)
            if runner.cancelled:
                break
            if i < scenario.repeat:
                time.sleep(4.0 if scenario.match else 0.5)   # let the recorder close the folder
    except KeyboardInterrupt:
        print('interrupted')
    summary = summarize(runs)
    print(f'=== {scenario.name}: {passed_runs}/{len(runs)} runs passed')
    for row in summary:
        timing = '' if row['mean_s'] is None else \
            f'mean {row["mean_s"]:.2f} s  min {row["min_s"]:.2f}  max {row["max_s"]:.2f}'
        print(f'  [{row["index"]:2d}] {row["passed"]}/{row["ran"]}  {timing:40s} {row["label"]}')
    time.sleep(0.3)
    path = save_report(node, scenario, runs, passed_runs, summary)
    print(f'report: {path}')
    executor.shutdown(timeout_sec=2.0)
    rclpy.try_shutdown()
    return 0 if passed_runs == len(runs) and runs else 1


if __name__ == '__main__':
    sys.exit(main())
