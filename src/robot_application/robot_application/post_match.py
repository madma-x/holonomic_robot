"""post_match_node: what the robot does between the task deadline and the match end.

At 85 s (/game/phase POST_MATCH) the strategy stops. This node then:
  1. waits `settle_s` for the robot to stop;
  2. checks that the whole footprint is inside our start zone (TF map -> base_footprint);
  3. inside: runs each of `tasks` (golden_egg, ball_launcher). Outside, or pose unknown:
     skips them, because the robot must be in the start zone for them;
     a task not yet in actions.yaml is skipped with "not defined";
  4. always runs `final_action` (release_all), preempting any job on its actuators.
Each task must end `end_margin_s` before the match end, or it is cancelled.
At 100 s game_state_manager cuts the pumps and the engine stops every job,
whatever happens here. Results go to /post_match/status (JSON) and the log.
"""

import json
import math
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
import numpy as np
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Float32, String
import tf2_ros
import yaml

from robot_actuators.action import RunAction
from robot_application.action_calls import PREEMPT, QUEUE, run_action
from robot_application.scenario import footprint

_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


# ------------------------------------------------------------ pure logic --

def inside_margin(poly: np.ndarray, zone_min, zone_max) -> float:
    """Smallest distance from a footprint vertex to the zone border (< 0: a vertex is out).

    The start zone is an axis-aligned rectangle and the footprint convex, so
    the footprint is inside exactly when all its vertices are."""
    (x0, y0), (x1, y1) = zone_min, zone_max
    return float(min(min(px - x0, x1 - px, py - y0, y1 - py) for px, py in poly))


def plan_tasks(inside: bool, pose_known: bool, tasks, defined) -> list:
    """[(task, run?, why)] for the post-match tasks."""
    plan = []
    for task in tasks:
        if task not in defined:
            plan.append((task, False, 'not defined in actions.yaml yet'))
        elif not pose_known:
            plan.append((task, False, 'robot pose unknown'))
        elif not inside:
            plan.append((task, False, 'robot not inside the start zone'))
        else:
            plan.append((task, True, 'inside the start zone'))
    return plan


# -------------------------------------------------------------- ROS node --

class PostMatchNode(Node):
    def __init__(self):
        super().__init__('post_match')
        self.declare_parameter('team', '')                 # '' = ask game_state_manager
        self.declare_parameter('field_file', '')           # '' = table_sim's field_2027.yaml
        self.declare_parameter('tasks', ['golden_egg', 'ball_launcher'])
        self.declare_parameter('final_action', 'release_all')
        self.declare_parameter('settle_s', 0.5)
        self.declare_parameter('match_total_sec', 0.0)    # 0 = game_state_manager's value
        self.declare_parameter('end_margin_s', 1.0)
        self.declare_parameter('zone_margin_m', 0.0)       # > 0: demand this much clearance
        self.declare_parameter('face_long_m', 0.22)
        self.declare_parameter('face_short_m', 0.08)
        self.declare_parameter('face_angles_deg', [0.0, 120.0, 240.0])
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        from table_sim.field import Field, default_field_file
        self._field = Field(self.get_parameter('field_file').value or default_field_file())
        self._group = ReentrantCallbackGroup()
        self._client = ActionClient(self, RunAction, 'run_action', callback_group=self._group)
        self._team_client = self.create_client(GetParameters, '/game_state_manager/get_parameters',
                                               callback_group=self._group)
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._status_pub = self.create_publisher(String, '/post_match/status', _LATCHED)
        self.create_subscription(String, '/game/phase', self._on_phase, 10,
                                 callback_group=self._group)
        self.create_subscription(Float32, '/game/match_time', self._on_time, 10,
                                 callback_group=self._group)
        self._phase = ''
        self._match_time = -1.0
        self._match_time_stamp = time.monotonic()
        self._lock = threading.Lock()
        self._worker = None
        self._defined = None
        self._match_total = 100.0
        self.get_logger().info('post_match ready')

    # ----------------------------------------------------------- inputs --

    def _on_time(self, msg: Float32) -> None:
        with self._lock:
            self._match_time = float(msg.data)
            self._match_time_stamp = time.monotonic()

    def _on_phase(self, msg: String) -> None:
        with self._lock:
            previous, self._phase = self._phase, msg.data
            start = msg.data == 'POST_MATCH' and previous != 'POST_MATCH' and (
                self._worker is None or not self._worker.is_alive())
            if start:
                self._worker = threading.Thread(target=self._run, daemon=True)
        if start:
            self._worker.start()

    def _now_match_time(self) -> float:
        with self._lock:
            if self._match_time < 0:
                return -1.0
            return self._match_time + (time.monotonic() - self._match_time_stamp)

    def _phase_is(self, *names) -> bool:
        with self._lock:
            return self._phase in names

    # ---------------------------------------------------------- sequence --

    def _run(self) -> None:
        log = self.get_logger()
        report = {'t_start': round(self._now_match_time(), 2), 'steps': []}
        log.info('post-match: task deadline reached')
        time.sleep(self.get_parameter('settle_s').value)

        team, total = self._game_params()
        self._match_total = total
        pose = self._pose()
        inside, margin = False, None
        if pose is not None and team in self._field.start_zones:
            poly = footprint(*pose, self.get_parameter('face_long_m').value,
                             self.get_parameter('face_short_m').value,
                             self.get_parameter('face_angles_deg').value)
            zone = np.asarray(self._field.start_zones[team].poly, float)
            margin = inside_margin(poly, zone.min(axis=0), zone.max(axis=0))
            inside = margin >= self.get_parameter('zone_margin_m').value
        report.update(team=team, pose=None if pose is None else [round(v, 3) for v in pose],
                      inside_start_zone=inside,
                      zone_margin_m=None if margin is None else round(margin, 3))
        log.info(f'post-match: team {team}, pose {report["pose"]}, inside start zone: {inside}'
                 + ('' if margin is None else f' (margin {margin:+.3f} m)'))

        tasks = list(self.get_parameter('tasks').value)
        for task, run, why in plan_tasks(inside, pose is not None, tasks, self._defined_actions()):
            if not run:
                log.warn(f'post-match: {task} skipped: {why}')
                report['steps'].append({'action': task, 'outcome': 'skipped', 'reason': why})
                continue
            report['steps'].append(self._call(task, QUEUE))

        report['steps'].append(self._call(self.get_parameter('final_action').value, PREEMPT))
        report['t_end'] = round(self._now_match_time(), 2)
        self._status_pub.publish(String(data=json.dumps(report)))
        log.info(f'post-match done: {json.dumps(report)}')

    def _call(self, action: str, policy: int) -> dict:
        log = self.get_logger()
        if self._phase_is('FINISHED', 'SETUP'):
            log.warn(f'post-match: {action} not started, match already over')
            return {'action': action, 'outcome': 'skipped', 'reason': 'match over'}
        t = self._now_match_time()
        budget = (self._match_total - self.get_parameter('end_margin_s').value - t
                  if t >= 0 else 10.0)
        if budget <= 0:
            log.warn(f'post-match: {action} skipped, no time left')
            return {'action': action, 'outcome': 'skipped', 'reason': 'no time left'}
        log.info(f'post-match: {action} (budget {budget:.1f} s)')
        r = run_action(self._client, action, policy=policy, timeout_s=budget)
        entry = {'action': action, 'outcome': r.outcome, 'reason': r.reason,
                 'message': r.message, 'duration_s': round(r.duration_s, 3)}
        text = f'post-match: {action} {r.outcome} ({r.reason}) {r.message}'
        if r.success:
            log.info(text)
        else:
            log.error(text)
        return entry

    def _defined_actions(self) -> set:
        """Actions in the engine's actions.yaml (cached: it is read at startup)."""
        if self._defined is None:
            try:
                path = os.path.join(get_package_share_directory('robot_actuators'),
                                    'config', 'actions.yaml')
                with open(path) as f:
                    self._defined = set((yaml.safe_load(f) or {}).get('actions', {}))
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'cannot read actions.yaml ({exc}): trying every task')
                return set(self.get_parameter('tasks').value)
        return self._defined

    def _pose(self):
        try:
            t = self._tf_buffer.lookup_transform(
                self.get_parameter('map_frame').value, self.get_parameter('base_frame').value,
                Time(), timeout=Duration(seconds=0.5))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'post-match: no robot pose ({exc})')
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def _game_params(self) -> tuple:
        """(team, match total s): own parameters if set, else game_state_manager's."""
        team = str(self.get_parameter('team').value)
        total = float(self.get_parameter('match_total_sec').value)
        if team in ('yellow', 'blue') and total > 0:
            return team, total
        values = []
        if self._team_client.wait_for_service(timeout_sec=0.3):
            done = threading.Event()
            future = self._team_client.call_async(
                GetParameters.Request(names=['team_color', 'match_total_sec']))
            future.add_done_callback(lambda _f: done.set())
            if done.wait(0.5) and future.result() is not None:
                values = future.result().values
        if team not in ('yellow', 'blue'):
            team = values[0].string_value if len(values) > 0 and values[0].string_value else 'unknown'
        if total <= 0:
            total = values[1].double_value if len(values) > 1 and values[1].double_value > 0 else 100.0
            if not (len(values) > 1 and values[1].double_value > 0):
                self.get_logger().warn('match length unknown: using 100 s')
        return team, total


def main(args=None):
    rclpy.init(args=args)
    node = PostMatchNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
