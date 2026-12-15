"""action_engine_node: ROS interface of the actuator action engine.

Serves the `run_action` action and publishes every step on /actuators/events.
Feetech moves go to feetech_node. Pumps and PWM servos are published on
/pump_cmd and /pwm_servo_cmd, the interface rp2040_bridge will subscribe to.
If nothing listens there the step fails, unless `mock_outputs:=true`.
"""

import math
import os
import threading
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from robot_actuators.action import MoveServo, RunAction
from robot_actuators.srv import SelfTest
from robot_actuators.msg import ActuatorEvent
from robot_hw_interfaces.msg import PumpCommand, PwmServoCommand, SafetyState, ServoState
from std_msgs.msg import String

from runtime_actuators.config import Config, FEETECH, PWM
from runtime_actuators.self_test import format_checks, run_self_test
from runtime_actuators.engine import (
    ActionEngine, CANCELLED, EngineEvent, OpResult, Policy, REASON_BLOCKED, REASON_HARDWARE,
    REASON_INVALID, REJECTED, Reading, SAFETY, SUCCEEDED,
)

_SAFETY_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
_RESPONSE_MARGIN_S = 1.0
_CANCEL_WAIT_S = 0.5
_FEEDBACK_PERIOD_S = 0.05


class _FeetechOp:
    def __init__(self, actuator, target_deg, speed, previous, deadline):
        self.actuator, self.target_deg, self.speed = actuator, target_deg, speed
        self.previous, self.deadline = previous, deadline
        self.sent = self.cancelled = self.finished = False
        self.cancel_deadline = math.inf
        self.goal_handle = None
        self.result = None


class _TimedOp:
    def __init__(self, target_deg, until):
        self.target_deg, self.until = target_deg, until


class _FailedOp:
    def __init__(self, result):
        self.result = result


class RosBackend:
    def __init__(self, node: Node, config: Config, group, mock_outputs: bool):
        self._node, self._config, self._mock_outputs = node, config, mock_outputs
        self._feetech = {a.id: a for a in config.actuators.values() if a.driver == FEETECH}
        self._states: dict[int, tuple[ServoState, int]] = {}
        self._states_lock = threading.Lock()
        self._last_op: dict[str, _FeetechOp] = {}
        self._client = ActionClient(node, MoveServo, 'move_servo', callback_group=group)
        self._pump_pub = node.create_publisher(PumpCommand, '/pump_cmd', 10)
        self._pwm_pub = node.create_publisher(PwmServoCommand, '/pwm_servo_cmd', 10)
        node.create_subscription(ServoState, '/servo_state', self._on_state, 50, callback_group=group)

    def _on_state(self, msg: ServoState) -> None:
        with self._states_lock:
            seq = self._states[msg.servo_id][1] + 1 if msg.servo_id in self._states else 1
            self._states[msg.servo_id] = (msg, seq)

    def _output_available(self, publisher) -> bool:
        return self._mock_outputs or publisher.get_subscription_count() > 0

    def begin_move(self, actuator, target_deg, speed_scale, now):
        if actuator.driver == PWM:
            if not self._output_available(self._pwm_pub):
                return _FailedOp(OpResult(False, REASON_HARDWARE,
                                          f'{actuator.name}: no driver on /pwm_servo_cmd'))
            self._pwm_pub.publish(PwmServoCommand(
                channel=actuator.id, enable=True, target_deg=float(target_deg)))
            return _TimedOp(target_deg, now + actuator.travel_s)

        speed = actuator.max_speed_deg_s * speed_scale
        with self._states_lock:
            entry = self._states.get(actuator.id)
        start = entry[0].position_deg if entry else (
            actuator.min_deg if target_deg > (actuator.min_deg + actuator.max_deg) / 2 else actuator.max_deg)
        deadline = now + abs(target_deg - start) / speed + actuator.timeout_s + _RESPONSE_MARGIN_S
        op = _FeetechOp(actuator, target_deg, speed, self._last_op.get(actuator.name), deadline)
        self._last_op[actuator.name] = op
        self._send(op, now)
        return op

    def _send(self, op: _FeetechOp, now: float) -> None:
        if op.sent or op.result is not None or op.cancelled:
            return
        previous = op.previous
        if previous is not None and not previous.finished and now < previous.cancel_deadline:
            return      # the old goal on this servo is still stopping
        op.previous = None
        if not self._client.server_is_ready():
            op.result = OpResult(False, REASON_HARDWARE, f'{op.actuator.name}: feetech_node not available')
            op.finished = True
            return
        op.sent = True
        goal = MoveServo.Goal(servo_id=op.actuator.id, target_deg=float(op.target_deg),
                              speed_deg_s=float(op.speed))
        self._client.send_goal_async(goal).add_done_callback(lambda f: self._on_response(op, f))

    def _on_response(self, op: _FeetechOp, future) -> None:
        handle = future.result()
        if not handle.accepted:
            op.result = OpResult(False, REASON_HARDWARE, f'{op.actuator.name}: goal refused')
            op.finished = True
            return
        op.goal_handle = handle
        if op.cancelled:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda f: self._on_result(op, f))

    @staticmethod
    def _on_result(op: _FeetechOp, future) -> None:
        wrapped = future.result()
        result = wrapped.result
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED and result.success:
            op.result = OpResult(True, reached_deg=result.final_deg)
        else:
            text = result.message.lower()
            if 'safety' in text or 'not safe' in text:      # feetech_node saw the cut first
                reason = SAFETY
            elif 'blocked' in text:
                reason = REASON_BLOCKED
            else:
                reason = REASON_HARDWARE
            op.result = OpResult(False, reason, result.message, result.final_deg)
        op.finished = True

    def poll_move(self, op, now):
        if isinstance(op, _FailedOp):
            return op.result
        if isinstance(op, _TimedOp):
            return OpResult(True, reached_deg=op.target_deg) if now >= op.until else None
        self._send(op, now)
        if op.result is not None:
            return op.result
        if now >= op.deadline:
            self.cancel_move(op)
            return OpResult(False, REASON_HARDWARE, f'{op.actuator.name}: no result from feetech_node')
        return None

    def cancel_move(self, op) -> None:
        if not isinstance(op, _FeetechOp) or op.finished:
            return
        op.cancelled = True
        op.cancel_deadline = time.monotonic() + _CANCEL_WAIT_S
        if not op.sent:
            op.finished = True
        elif op.goal_handle is not None:
            op.goal_handle.cancel_goal_async()

    def set_pump(self, actuator, enable):
        if not self._output_available(self._pump_pub):
            return False, f'{actuator.name}: no driver on /pump_cmd'
        self._pump_pub.publish(PumpCommand(pump_id=actuator.id, enable=bool(enable)))
        return True, 'OK'

    def read(self, actuator):
        if actuator.driver != FEETECH:
            return None
        with self._states_lock:
            entry = self._states.get(actuator.id)
        if entry is None or entry[0].state != ServoState.ONLINE:
            return None
        msg, seq = entry
        return Reading(msg.position_deg, msg.current_ma, seq)

    def telemetry(self, actuator) -> dict:
        """Last /servo_state of a Feetech servo, for the self-test."""
        with self._states_lock:
            entry = self._states.get(actuator.id) if actuator.driver == FEETECH else None
        if entry is None:
            return {}
        msg = entry[0]
        return {'temperature_c': msg.temperature_c, 'voltage_v': msg.voltage_v,
                'error_flags': msg.error_flags}

    def not_ready(self):
        with self._states_lock:
            return [a.name for sid, a in self._feetech.items()
                    if sid not in self._states or self._states[sid][0].state != ServoState.ONLINE]


_MATCH_PHASES = ('EARLY', 'MID', 'LATE', 'ENDGAME', 'POST_MATCH')


class ActionEngineNode(Node):
    def __init__(self):
        super().__init__('action_engine')
        config_dir = os.path.join(get_package_share_directory('robot_actuators'), 'config')
        self.declare_parameter('actuators_file', os.path.join(config_dir, 'actuators.yaml'))
        self.declare_parameter('actions_file', os.path.join(config_dir, 'actions.yaml'))
        self.declare_parameter('tick_hz', 100.0)
        self.declare_parameter('safety_timeout_sec', 2.0)
        self.declare_parameter('recovery_timeout_sec', 5.0)
        self.declare_parameter('recovery_speed_scale', 0.5)
        self.declare_parameter('mock_outputs', False)

        config = Config.load(self.get_parameter('actuators_file').value,
                             self.get_parameter('actions_file').value)
        self._safety_timeout = self.get_parameter('safety_timeout_sec').value
        self._last_safety = time.monotonic()
        self._safe = False
        self._safety_lock = threading.Lock()

        io_group = ReentrantCallbackGroup()
        mock_outputs = self.get_parameter('mock_outputs').value
        if mock_outputs:
            self.get_logger().warn('MOCK OUTPUTS: pump and PWM commands are not checked.')
        self._event_pub = self.create_publisher(
            ActuatorEvent, '/actuators/events',
            QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self._config = config
        self._backend = RosBackend(self, config, io_group, mock_outputs)
        self._phase = 'SETUP'
        self._self_test_lock = threading.Lock()
        self._engine = ActionEngine(
            config, self._backend, time.monotonic,
            on_event=self._publish_event, safe=False,
            recovery_timeout_s=self.get_parameter('recovery_timeout_sec').value,
            recovery_speed_scale=self.get_parameter('recovery_speed_scale').value)

        safety_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(SafetyState, '/safety_state', self._on_safety, _SAFETY_QOS,
                                 callback_group=safety_group)
        self.create_timer(0.1, self._safety_watchdog, callback_group=safety_group)
        # game_state_manager: FINISHED = 100 s (or stop), SETUP/EARLY = reset or new match.
        self.create_subscription(String, '/game/phase', self._on_phase, 10,
                                 callback_group=safety_group)
        self.create_timer(1.0 / self.get_parameter('tick_hz').value, self._engine.tick,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self._server = ActionServer(
            self, RunAction, 'run_action',
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            execute_callback=self._execute,
            callback_group=ReentrantCallbackGroup(),
        )
        self.create_service(SelfTest, '/actuators/self_test', self._self_test,
                            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(
            f'action_engine ready: {len(config.actuators)} actuators, {len(config.actions)} actions')

    def _on_safety(self, msg: SafetyState) -> None:
        safe = msg.state == SafetyState.SAFE_ON
        with self._safety_lock:
            self._last_safety = time.monotonic()
            self._safe = safe
        self._engine.set_safety(safe)

    def _on_phase(self, msg: String) -> None:
        self._phase = msg.data
        if msg.data == 'FINISHED':
            self._engine.set_match_over(True)
        elif msg.data in ('SETUP', 'EARLY'):
            self._engine.set_match_over(False)

    def _self_test(self, request, response):
        if self._phase in _MATCH_PHASES:
            response.success, response.message = False, f'refused: match running ({self._phase})'
            return response
        if not self._self_test_lock.acquire(blocking=False):
            response.success, response.message = False, 'refused: a self-test is already running'
            return response
        try:
            self.get_logger().info('self-test started')
            checks = run_self_test(self._engine, self._config, list(request.actuators) or None,
                                   telemetry=self._backend.telemetry, settle_s=0.2)
        finally:
            self._self_test_lock.release()
        failed = [c.name for c in checks if not c.ok]
        response.success = bool(checks) and not failed
        response.message = (f'all {len(checks)} actuators OK' if response.success
                            else f'{len(failed)} of {len(checks)} failed: {", ".join(failed)}')
        response.names = [c.name for c in checks]
        response.drivers = [c.driver for c in checks]
        response.ok = [c.ok for c in checks]
        response.details = [c.detail for c in checks]
        response.position_deg = [float(c.position_deg) for c in checks]
        response.current_ma = [float(c.current_ma) for c in checks]
        response.temperature_c = [float(c.temperature_c) for c in checks]
        response.voltage_v = [float(c.voltage_v) for c in checks]
        report = format_checks(checks)
        text = f'self-test: {response.message}\n{report}'
        if response.success:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        return response

    def _safety_watchdog(self) -> None:
        with self._safety_lock:
            expired = self._safe and time.monotonic() - self._last_safety > self._safety_timeout
            if expired:
                self._safe = False
        if expired:
            self.get_logger().warn('Safety watchdog timeout: aborting all actuator jobs.')
            self._engine.set_safety(False)

    def _publish_event(self, event: EngineEvent) -> None:
        try:        # reporting must never be able to stop the actuators
            msg = ActuatorEvent(
                job_id=event.job_id, action=event.action, kind=event.kind, step=event.step,
                actuator=event.actuator, target_deg=float(event.target_deg),
                reached_deg=float(event.reached_deg), current_ma=float(event.current_ma),
                duration_s=float(event.duration_s), message=event.message)
            msg.stamp = self.get_clock().now().to_msg()
            self._event_pub.publish(msg)
            if event.kind == 'step_failed':
                self.get_logger().error(f'{event.action} {event.step}: {event.message}')
            elif event.kind == 'engine':
                self.get_logger().info(event.message)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'event reporting failed: {exc}')

    def _execute(self, goal_handle):
        goal = goal_handle.request
        result = RunAction.Result()
        args = {}
        for item in goal.args:
            key, separator, value = item.partition('=')
            if not separator or not key:
                return self._refuse(goal_handle, result, REASON_INVALID, f'bad argument `{item}`')
            args[key] = value
        try:
            policy = Policy(goal.policy)
        except ValueError:
            return self._refuse(goal_handle, result, REASON_INVALID, f'bad policy {goal.policy}')

        finished = threading.Event()
        outcome = []

        def on_done(job_result):
            outcome.append(job_result)
            finished.set()

        scale = goal.speed_scale if goal.speed_scale != 0 else 1.0
        submission = self._engine.submit(goal.action, args, policy, float(scale), on_done)
        if not submission.accepted:
            return self._refuse(goal_handle, result, submission.reason, submission.message)

        feedback = RunAction.Feedback(job_id=submission.job_id)
        cancel_sent = False
        while not finished.wait(_FEEDBACK_PERIOD_S):
            if goal_handle.is_cancel_requested and not cancel_sent:
                cancel_sent = True
                self._engine.cancel(submission.job_id)
            feedback.state, feedback.step, elapsed, feedback.last_event = \
                self._engine.status(submission.job_id)
            feedback.elapsed_s = float(elapsed)
            goal_handle.publish_feedback(feedback)

        job = outcome[0]
        result.success = job.success
        result.job_id = job.job_id
        result.outcome = job.outcome
        result.reason = job.reason
        result.message = job.message
        result.failed_step = job.failed_step
        result.duration_s = float(job.duration_s)
        result.events = list(job.events)
        if job.outcome == SUCCEEDED:
            goal_handle.succeed()
        elif job.outcome == CANCELLED and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    @staticmethod
    def _refuse(goal_handle, result, reason: str, message: str):
        result.success = False
        result.outcome = REJECTED
        result.reason = reason
        result.message = message
        goal_handle.abort()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = ActionEngineNode()
    executor = MultiThreadedExecutor(num_threads=16)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
