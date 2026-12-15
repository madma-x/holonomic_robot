"""face_tool_node: the real robot's /face_tool action server.

Same contract as the simulator's (table_sim_interfaces/FaceTool), built on the
action engine (`run_action`): FaceToolLogic turns each goal into engine actions,
this node runs them, tracks the load and publishes it on /robot/load.

- Face 0 work uses the engine's QUEUE policy, other faces REJECT. After the last
  vertical box of a face-0 drop, flip_back runs in the background once the robot
  has moved `flip_back_min_move_m` (TF map -> base_footprint); face-0 goals wait for it.
- The door lid's two drives are straight FollowPath moves done here for now
  (`door_drive_enabled: false` skips them, for bench tests without Nav2).
- /safety_state SAFE_OFF: running goals abort and the load becomes `suspect`;
  back to SAFE_ON the engine resets to stow, so the load is empty.
  /game/phase SETUP: load empty.
- Sensor node (`sensors_enabled`, default true): /sensors/spots give the spot height at face 0
  (PREPARE_PICK result, PICK fallback), /sensors/status the held count, /sensors/events correct
  the load (lost box, failed pick, drop check). Commands out on /sensors/command: EXPECT_HOLD
  after a face-0 pick, PICKED when the arms retract, RELEASED at each drop.
- Face-0 arms: a watcher retracts them (retract_arms) once the robot has moved after the pick,
  or has left the approach point without picking.
- /face_tool/set_load (String JSON, e.g. {"face0": 3}) hand-loads a test setup (not in a match).
"""

import json
import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Time as TimeMsg
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path as PathMsg
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
import tf2_ros

from robot_actuators.action import RunAction
from robot_hw_interfaces.msg import SafetyState, SensorEvent, SensorStatus, SpotState, SpotStateArray
from robot_application.action_calls import QUEUE, REJECT, _wait, run_action
from robot_application.face_tool_logic import FaceToolLogic, Refusal, flip_back_due
from robot_application.scenario import FACE_ANGLES_DEG, drive_target
from table_sim.geometry import truncated_triangle_apothem
from table_sim_interfaces.action import FaceTool

_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)
SPOT_RANGE_M = 0.4          # spot taken as 'the one at face 0' within this of the tool point
BOX_CENTRE_M = 0.055        # half the box height: dropped boxes lie this far past the face
_MATCH_PHASES = ('EARLY', 'MID', 'LATE', 'ENDGAME', 'POST_MATCH')


class FaceToolNode(Node):
    def __init__(self):
        super().__init__('face_tool_node')
        self.declare_parameter('door_drive_enabled', True)
        self.declare_parameter('door_drive_forward_m', 0.03)    # PLACEHOLDER, measure on the table
        self.declare_parameter('door_drive_lateral_m', 0.02)    # PLACEHOLDER
        self.declare_parameter('door_back_out_m', 0.15)
        self.declare_parameter('flip_back_min_move_m', 0.10)
        self.declare_parameter('step_timeout_s', 30.0)
        self.declare_parameter('follow_controller', 'FollowPath')
        self.declare_parameter('sensors_enabled', True)
        self.declare_parameter('holding_face', 0)
        self.declare_parameter('retract_after_m', 0.03)
        self.declare_parameter('abandon_move_m', 0.10)
        p = self.get_parameter
        self._drive_enabled = p('door_drive_enabled').value
        self._flip_min_move = p('flip_back_min_move_m').value
        self._step_timeout = p('step_timeout_s').value
        self._controller = p('follow_controller').value
        self._sensors = p('sensors_enabled').value
        self._apothem = truncated_triangle_apothem(0.22, 0.08)
        self._spots = None                      # latest SpotStateArray
        self._held = None                       # sensor node's held count, None = unknown
        self.logic = FaceToolLogic(holding_face=p('holding_face').value,
                                   retract_after_m=p('retract_after_m').value,
                                   abandon_move_m=p('abandon_move_m').value,
                                   door_forward=p('door_drive_forward_m').value,
                                   door_lateral=p('door_drive_lateral_m').value,
                                   door_back_out=p('door_back_out_m').value)
        self._lock = threading.Lock()           # guards self.logic and the fields below
        self._cancels = set()                   # one threading.Event per running goal
        self._flip_origin = None                # where the last vertical box was dropped
        self._flip_running = False
        self._arms_running = False
        self._safe = None
        self._phase = 'SETUP'

        group = ReentrantCallbackGroup()
        self._engine = ActionClient(self, RunAction, 'run_action', callback_group=group)
        self._follow = ActionClient(self, FollowPath, '/follow_path', callback_group=group)
        self._tf = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf, self)
        self._load_pub = self.create_publisher(String, '/robot/load', _LATCHED)
        self.create_subscription(SafetyState, '/safety_state', self._on_safety, _LATCHED,
                                 callback_group=group)
        self.create_subscription(String, '/game/phase', self._on_phase, 10, callback_group=group)
        self.create_subscription(String, '/face_tool/set_load', self._on_set_load, 10,
                                 callback_group=group)
        self.create_timer(0.1, self._flip_back_watch, callback_group=group)
        self.create_timer(0.1, self._arm_watch, callback_group=group)
        self._cmd_pub = self.create_publisher(String, '/sensors/command', 10)
        if self._sensors:
            self.create_subscription(SpotStateArray, '/sensors/spots', self._on_spots, 10,
                                     callback_group=group)
            self.create_subscription(SensorEvent, '/sensors/events',
                                     self._on_sensor_event, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE),
                                     callback_group=group)
            self.create_subscription(SensorStatus, '/sensors/status', self._on_status, _LATCHED,
                                     callback_group=group)
        self._server = ActionServer(
            self, FaceTool, '/face_tool', execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=group)
        self._publish_load()
        self.get_logger().info('face_tool ready')

    # --------------------------------------------------------------- load --

    def _publish_load(self):        # call with the lock held, or before spinning
        self._load_pub.publish(String(data=json.dumps(self.logic.load())))

    def _on_set_load(self, msg: String):
        if self._phase in _MATCH_PHASES:
            self.get_logger().warn('set_load refused: match running')
            return
        try:
            counts = json.loads(msg.data)
            with self._lock:
                self.logic.set_load(counts)
                self._publish_load()
        except (ValueError, TypeError, AttributeError, IndexError) as exc:
            self.get_logger().error(f'set_load: bad JSON {msg.data!r}: {exc}')

    def _on_phase(self, msg: String):
        self._phase = msg.data
        if msg.data == 'SETUP':
            with self._lock:
                self.logic.reset()
                self._publish_load()

    def _on_safety(self, msg: SafetyState):
        safe = msg.state == SafetyState.SAFE_ON
        if msg.state == SafetyState.RECOVERING or safe == self._safe:
            return
        was_safe, self._safe = self._safe, safe
        with self._lock:
            if not safe:
                self.get_logger().warn('safety cut: goals aborted, load unknown')
                self.logic.mark_unknown()
                for event in self._cancels:
                    event.set()
            elif was_safe is False:
                self.get_logger().info('safety back: engine reset to stow, load empty')
                self.logic.reset()
            self._publish_load()

    # ------------------------------------------------------------ the goal --

    def _execute(self, goal_handle):
        g = goal_handle.request
        with self._lock:
            height, spot = self._spot_at_face0() if int(g.face) == 0 else (255, None)
            plan = self.logic.plan(int(g.face), int(g.mode), int(g.count), height, spot)
            self._publish_load()
        result = FaceTool.Result()
        if isinstance(plan, Refusal):
            goal_handle.abort()
            result.message = plan.message
            return result
        cancel = threading.Event()
        with self._lock:
            self._cancels.add(cancel)
        ok, reason, message = self._run_plan(goal_handle, plan, cancel)
        with self._lock:
            self._cancels.discard(cancel)
            res = self.logic.complete(plan, ok, reason, message, pose=self._pose(), held=self._held)
            if res.flip_back_scheduled:
                self._flip_origin = self._pose_xy()     # None: the watcher takes the first pose
            self._publish_load()
        result.success, result.count, result.message = res.success, res.count, res.message
        for cmd in res.commands:
            self._send_command(cmd, plan.face)
        log = self.get_logger()
        text = f'face {plan.face} {plan.kind}: {res.message} (count {res.count})'
        if res.success:
            log.info(text)
        else:
            log.warn(text)
        if reason == 'cancelled':
            goal_handle.canceled()
        elif res.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _run_plan(self, goal_handle, plan, cancel):
        """Run the plan's steps. Returns (ok, reason, message); reason 'cancelled' when stopped."""
        policy = QUEUE if plan.face == 0 else REJECT
        while plan.face == 0 and self._flip_back_pending():
            self._feedback(goal_handle, 'waiting_flip_back', 0.0)
            time.sleep(0.05)
            if goal_handle.is_cancel_requested:
                return False, 'cancelled', 'canceled'
            if cancel.is_set():
                return False, 'safety', 'safety cut'
        n = len(plan.steps)
        for i, step in enumerate(plan.steps):
            if goal_handle.is_cancel_requested:
                cancel.set()
            self._feedback(goal_handle, step.phase, i / n)
            if step.drive is not None:
                ok, message = self._drive(*step.drive, cancel)
                outcome, reason = ('succeeded', 'ok') if ok else ('failed', 'hardware')
            else:
                r = run_action(self._engine, step.action, step.args, policy,
                               timeout_s=self._step_timeout, cancel=cancel)
                ok, outcome, reason, message = r.success, r.outcome, r.reason, r.message
            if not ok:
                if goal_handle.is_cancel_requested:
                    return False, 'cancelled', 'canceled'
                if outcome in ('safety', 'cancelled') or cancel.is_set():
                    return False, 'safety', 'safety cut'
                return False, reason, f'{step.action or "drive"} {outcome}/{reason}: {message}'
        self._feedback(goal_handle, plan.steps[-1].phase, 1.0)
        return True, 'ok', ''

    def _feedback(self, goal_handle, phase, progress):
        goal_handle.publish_feedback(FaceTool.Feedback(phase=phase, progress=float(progress)))

    # ------------------------------------------------------- sensor node --

    def _send_command(self, cmd, face=0):
        """Send a logic command on /sensors/command (RELEASED gets the pose of the dropped boxes)."""
        if not self._sensors:
            return
        cmd = dict(cmd)
        if cmd['cmd'] == 'RELEASED':
            pose = self._pose()
            if pose is None:
                self.get_logger().warn('RELEASED not sent: no robot pose')
                return
            heading = pose[2] + math.radians(FACE_ANGLES_DEG[face])
            d = self._apothem + BOX_CENTRE_M
            cmd.update(x=pose[0] + d * math.cos(heading), y=pose[1] + d * math.sin(heading),
                       yaw=math.atan2(math.sin(heading + math.pi / 2), math.cos(heading + math.pi / 2)))
        self._cmd_pub.publish(String(data=json.dumps(cmd)))

    def _spot_at_face0(self):
        """(height, (index, label)) of the spot nearest face 0's tool point, (255, None) if none."""
        pose, spots = self._pose(), self._spots
        if not self._sensors or pose is None or spots is None or spots.stale:
            return 255, None
        tx, ty = pose[0] + self._apothem * math.cos(pose[2]), pose[1] + self._apothem * math.sin(pose[2])
        best = min(spots.spots, key=lambda s: math.hypot(s.x - tx, s.y - ty), default=None)
        if best is None or math.hypot(best.x - tx, best.y - ty) > SPOT_RANGE_M:
            return 255, None
        height = {SpotState.EMPTY: 0, SpotState.BOX_1: 1, SpotState.BOX_2: 2,
                  SpotState.BOX_3: 3}.get(best.state, 255)
        return height, (int(best.index), best.label)

    def _on_spots(self, msg: SpotStateArray):
        self._spots = msg

    def _on_status(self, msg: SensorStatus):
        self._held = None if (not msg.link_ok or msg.held > 3) else int(msg.held)

    def _on_sensor_event(self, msg: SensorEvent):
        e, arg, logic = msg.event, int(msg.arg), self.logic
        with self._lock:
            if e == SensorEvent.HOLD_STARTED:
                logic.hold_started(arg if arg <= 3 else None)
            elif e == SensorEvent.HELD_COUNT_CHANGED:
                logic.held_count_changed(arg)
            elif e == SensorEvent.HOLD_LOST:
                logic.hold_lost()
            elif e == SensorEvent.BOX_REAPPEARED:
                logic.box_reappeared(arg)
            elif e == SensorEvent.DROP_CONFIRMED:
                logic.drop_confirmed(arg)
            elif e == SensorEvent.DROP_FAILED:
                logic.drop_failed()
            else:
                return
            self._publish_load()

    # ---------------------------------------------------------- arm watch --

    def _arm_watch(self):
        with self._lock:
            if self._arms_running or 0 in self.logic.busy or not self.logic.arm_watch(self._pose()):
                return
            self._arms_running = True
        threading.Thread(target=self._run_retract, daemon=True).start()

    def _run_retract(self):
        self.get_logger().info('arms: robot has moved, retracting')
        r = run_action(self._engine, 'retract_arms', policy=QUEUE, timeout_s=self._step_timeout)
        if not r.success:
            self.get_logger().error(f'retract_arms failed: {r.outcome}/{r.reason}: {r.message}')
        with self._lock:
            commands = self.logic.arms_retracted(r.success)
            self._arms_running = False
            self._publish_load()
        for cmd in commands:
            self._send_command(cmd)

    # ---------------------------------------------------------- flip_back --

    def _flip_back_pending(self):
        with self._lock:
            return self.logic.flip_back_pending

    def _pose_xy(self):
        try:
            t = self._tf.lookup_transform('map', 'base_footprint', Time(),
                                          timeout=Duration(seconds=0.05)).transform.translation
        except Exception:  # noqa: BLE001  (no TF yet)
            return None
        return t.x, t.y

    def _pose(self):
        """(x, y, yaw) of base_footprint in map, or None."""
        try:
            t = self._tf.lookup_transform('map', 'base_footprint', Time(),
                                          timeout=Duration(seconds=0.05)).transform
        except Exception:  # noqa: BLE001
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def _flip_back_watch(self):
        with self._lock:
            if not self.logic.flip_back_pending or self._flip_running:
                return
            pos = self._pose_xy()
            if self._flip_origin is None:
                self._flip_origin = pos
            if not flip_back_due(self._flip_origin, pos, self._flip_min_move):
                return
            self._flip_running = True
        threading.Thread(target=self._run_flip_back, daemon=True).start()

    def _run_flip_back(self):
        self.get_logger().info('flip_back: robot has moved away, flipping face 0 back')
        r = run_action(self._engine, 'flip_back', policy=QUEUE, timeout_s=self._step_timeout)
        if not r.success:
            self.get_logger().error(f'flip_back failed: {r.outcome}/{r.reason}: {r.message}')
        with self._lock:
            self.logic.flip_back_finished(r.success)
            self._flip_running, self._flip_origin = False, None
            self._publish_load()

    # -------------------------------------------------------------- drive --

    def _drive(self, forward, lateral, cancel):
        """Straight FollowPath move (forward, lateral) in face 0's frame from the current pose."""
        if not self._drive_enabled:
            self.get_logger().info(f'drive skipped (door_drive_enabled false): '
                                   f'forward {forward:+.3f} m, lateral {lateral:+.3f} m')
            return True, 'skipped'
        if not self._follow.wait_for_server(timeout_sec=2.0):
            return False, 'follow_path not available'
        try:
            t = self._tf.lookup_transform('map', 'base_footprint', Time(), timeout=Duration(seconds=1.0))
        except Exception:  # noqa: BLE001
            return False, 'no robot pose (map -> base_footprint)'
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x0, y0 = t.transform.translation.x, t.transform.translation.y
        x1, y1, yaw = drive_target((x0, y0, yaw), forward, lateral, 0)
        n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / 0.05))
        path = PathMsg()
        path.header.frame_id = 'map'
        path.header.stamp = TimeMsg()       # zero = latest TF
        for i in range(n + 1):
            ps = PoseStamped(header=path.header)
            ps.pose.position.x, ps.pose.position.y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        send = self._follow.send_goal_async(FollowPath.Goal(path=path, controller_id=self._controller))
        if not _wait(send, 3.0) or send.result() is None or not send.result().accepted:
            return False, 'FollowPath goal refused'
        handle = send.result()
        done = handle.get_result_async()
        end = time.monotonic() + 15.0
        while not _wait(done, 0.05):
            if cancel.is_set() or time.monotonic() > end:
                _wait(handle.cancel_goal_async(), 1.0)
                return False, 'drive cancelled' if cancel.is_set() else 'drive timeout'
        status = done.result().status
        return status == 4, 'reached' if status == 4 else f'Nav2 status {status}'


def main(args=None):
    rclpy.init(args=args)
    node = FaceToolNode()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
