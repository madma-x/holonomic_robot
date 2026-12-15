"""ROS interface layer for the robot GUI."""

from __future__ import annotations

import json
import threading
import time
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, Float32, Int32, String
from std_srvs.srv import Trigger

from robot_actuators.msg import ActuatorEvent
from robot_actuators.srv import SelfTest
from robot_hw_interfaces.msg import PumpState, SafetyState, ServoState


@dataclass
class GuiSnapshot:
    """Thread-safe snapshot of ROS-backed GUI data."""

    time_remaining: float = 0.0
    score: int = 0
    phase: str = "SETUP"
    match_active: bool = False
    match_ready: bool = False
    strategy_state: str = "-"
    recorder_status: str = "-"
    last_action: str = "-"

    safety_state: str = "UNKNOWN"
    servo_summary: str = "No data"
    pump_summary: str = "No data"

    service_feedback: str = "Ready"

    # Check actuators (action_engine self-test). None = never run.
    actuator_check_ok: Optional[bool] = None
    actuator_check_running: bool = False
    actuator_check_summary: str = "Not run"
    actuator_check_lines: List[str] = field(default_factory=list)

    last_update: Dict[str, float] = field(default_factory=dict)


class RobotGuiRosInterface(Node):
    """ROS subscriptions and service clients for GUI controls."""

    def __init__(self):
        super().__init__('robot_gui')

        self.declare_parameter('window_title', 'Holonomic Robot Match GUI')
        self.declare_parameter('fullscreen', False)
        self.declare_parameter('min_width', 480)
        self.declare_parameter('min_height', 800)
        self.declare_parameter('poll_interval_ms', 100)

        self.declare_parameter('game_start_service', '/game/start_match')
        self.declare_parameter('game_stop_service', '/game/stop_match')
        self.declare_parameter('game_reset_pose_service', '/game/reset_pose')
        self.declare_parameter('game_state_manager_node_name', '/game_state_manager')
        self.declare_parameter('initial_pose_topic', '/initialpose')
        self.declare_parameter('initial_pose_frame', 'map')
        self.declare_parameter('initial_pose_x', 0.2)
        self.declare_parameter('initial_pose_y', 0.2)
        self.declare_parameter('initial_pose_yaw', 0.0)
        self.declare_parameter('reset_odom_topic', '/reset_odom')
        self.declare_parameter('self_test_service', '/actuators/self_test')

        self.declare_parameter('topic_time_remaining', '/game/time_remaining')
        self.declare_parameter('topic_score', '/game/score')
        self.declare_parameter('topic_phase', '/game/phase')
        self.declare_parameter('topic_match_active', '/game/match_active')
        self.declare_parameter('topic_match_ready', '/game/match_ready')
        self.declare_parameter('topic_strategy_status', '/strategy/status')
        self.declare_parameter('topic_recorder_status', '/match_recorder/status')
        self.declare_parameter('topic_actuator_events', '/actuators/events')
        self.declare_parameter('topic_safety_state', '/safety_state')
        self.declare_parameter('topic_servo_state', '/servo_state')
        self.declare_parameter('topic_pump_state', '/pump_state')

        self.declare_parameter('stale_timeout_sec', 1.5)

        self._lock = threading.Lock()
        self._snapshot = GuiSnapshot()
        self._stale_timeout_sec = float(self.get_parameter('stale_timeout_sec').value)

        self._servo_online = 0
        self._servo_total = 0
        self._pump_on = 0
        self._pump_total = 0
        self._servo_states: Dict[int, int] = {}
        self._pump_states: Dict[int, int] = {}

        self._service_clients = {
            'start_match': self.create_client(Trigger, str(self.get_parameter('game_start_service').value)),
            'stop_match': self.create_client(Trigger, str(self.get_parameter('game_stop_service').value)),
            'reset_pose': self.create_client(Trigger, str(self.get_parameter('game_reset_pose_service').value)),
        }
        self._self_test_client = self.create_client(
            SelfTest, str(self.get_parameter('self_test_service').value))
        self._game_state_params = AsyncParameterClient(
            self,
            str(self.get_parameter('game_state_manager_node_name').value),
        )
        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            str(self.get_parameter('initial_pose_topic').value),
            10,
        )
        self._match_ready_pub = self.create_publisher(
            Bool,
            str(self.get_parameter('topic_match_ready').value),
            10,
        )
        self._reset_odom_pub = self.create_publisher(
            Empty,
            str(self.get_parameter('reset_odom_topic').value),
            10,
        )

        self.create_subscription(
            Float32,
            str(self.get_parameter('topic_time_remaining').value),
            self._time_cb,
            10,
        )
        self.create_subscription(
            Int32,
            str(self.get_parameter('topic_score').value),
            self._score_cb,
            10,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('topic_phase').value),
            self._phase_cb,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('topic_match_active').value),
            self._active_cb,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('topic_match_ready').value),
            self._match_ready_cb,
            10,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('topic_strategy_status').value),
            self._strategy_cb,
            10,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('topic_recorder_status').value),
            self._recorder_cb,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            ActuatorEvent,
            str(self.get_parameter('topic_actuator_events').value),
            self._actuator_event_cb,
            QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(
            SafetyState,
            str(self.get_parameter('topic_safety_state').value),
            self._safety_cb,
            10,
        )
        self.create_subscription(
            ServoState,
            str(self.get_parameter('topic_servo_state').value),
            self._servo_cb,
            10,
        )
        self.create_subscription(
            PumpState,
            str(self.get_parameter('topic_pump_state').value),
            self._pump_cb,
            10,
        )

    def snapshot(self) -> GuiSnapshot:
        """Get a copy of current state, marking stale fields where needed."""
        with self._lock:
            snap = GuiSnapshot(
                time_remaining=self._snapshot.time_remaining,
                score=self._snapshot.score,
                phase=self._snapshot.phase,
                match_active=self._snapshot.match_active,
                match_ready=self._snapshot.match_ready,
                strategy_state=self._snapshot.strategy_state,
                recorder_status=self._snapshot.recorder_status,
                last_action=self._snapshot.last_action,
                safety_state=self._snapshot.safety_state,
                servo_summary=self._snapshot.servo_summary,
                pump_summary=self._snapshot.pump_summary,
                service_feedback=self._snapshot.service_feedback,
                actuator_check_ok=self._snapshot.actuator_check_ok,
                actuator_check_running=self._snapshot.actuator_check_running,
                actuator_check_summary=self._snapshot.actuator_check_summary,
                actuator_check_lines=list(self._snapshot.actuator_check_lines),
                last_update=dict(self._snapshot.last_update),
            )
        self._apply_stale_flags(snap)
        return snap

    def call_named_service(self, service_key: str):
        """Call a known Trigger service asynchronously."""
        client = self._service_clients.get(service_key)
        if client is None:
            self._set_feedback(f'Unknown action: {service_key}')
            return

        if not client.wait_for_service(timeout_sec=0.2):
            self._set_feedback(f'Service unavailable: {service_key}')
            return

        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self._on_service_result(service_key, f))
        self._set_feedback(f'Calling {service_key}...')

    def run_actuator_check(self):
        """Ask action_engine to test every actuator (refused by the engine during a match)."""
        with self._lock:
            if self._snapshot.actuator_check_running:
                return
        if not self._self_test_client.wait_for_service(timeout_sec=0.2):
            self._set_feedback('Check actuators: action_engine not available')
            return
        with self._lock:
            self._snapshot.actuator_check_running = True
            self._snapshot.actuator_check_summary = 'Running...'
            self._snapshot.actuator_check_lines = []
        future = self._self_test_client.call_async(SelfTest.Request())
        future.add_done_callback(self._on_actuator_check)
        self._set_feedback('Check actuators: running (each actuator moves a little)')

    def _on_actuator_check(self, future):
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            response, error_text = None, str(error)
        else:
            error_text = 'no response'
        ok, summary, lines = format_self_test(response, error_text)
        with self._lock:
            self._snapshot.actuator_check_running = False
            self._snapshot.actuator_check_ok = ok
            self._snapshot.actuator_check_summary = summary
            self._snapshot.actuator_check_lines = lines
        self._set_feedback(f'Check actuators: {summary}')

    def reset_to_initial_position(self):
        """Publish initial pose so odometry/localization returns to configured start."""
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('initial_pose_frame').value)

        x = float(self.get_parameter('initial_pose_x').value)
        y = float(self.get_parameter('initial_pose_y').value)
        yaw = float(self.get_parameter('initial_pose_yaw').value)

        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0

        half_yaw = yaw * 0.5
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(half_yaw)
        msg.pose.pose.orientation.w = math.cos(half_yaw)

        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.09

        self._initial_pose_pub.publish(msg)
        self._set_feedback(
            f'Initial pose published: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f} rad'
        )

    def reset_odom(self):
        """Publish a trigger telling the odometry sensor (i2c_node) to zero itself."""
        self._reset_odom_pub.publish(Empty())
        self._set_feedback('Reset odom triggered.')

    def set_game_team_color(self, team_color: str):
        """Set game_state_manager team_color parameter from GUI selection."""
        normalized = str(team_color).strip().lower()
        if normalized not in ('blue', 'yellow'):
            self._set_feedback(f'Invalid team color: {team_color}')
            return None

        if not self._game_state_params.wait_for_services(timeout_sec=0.2):
            self._set_feedback('Service unavailable: game_state_manager team_color')
            return None

        param = Parameter('team_color', Parameter.Type.STRING, normalized)
        future = self._game_state_params.set_parameters([param])
        future.add_done_callback(lambda f: self._on_team_color_result(normalized, f))
        self._set_feedback(f'Setting team_color={normalized} on game_state_manager...')
        return future

    def publish_match_ready(self, ready: bool):
        """Publish operator match-ready state."""
        msg = Bool()
        msg.data = bool(ready)
        self._match_ready_pub.publish(msg)

        with self._lock:
            self._snapshot.match_ready = bool(ready)
            self._snapshot.last_update['match_ready'] = time.monotonic()

        self._set_feedback(f'Match Ready published: {bool(ready)}')

    def _on_team_color_result(self, team_color: str, future):
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self._set_feedback(f'set team_color failed: {error}')
            return

        if not result:
            self._set_feedback('set team_color failed: no response')
            return

        results = result.results if hasattr(result, 'results') else result
        first = results[0]
        if first.successful:
            self._set_feedback(f'OK team_color set to {team_color}')
            return

        reason = str(first.reason) if getattr(first, 'reason', '') else 'unknown reason'
        self._set_feedback(f'FAIL set team_color: {reason}')

    @property
    def poll_interval_ms(self) -> int:
        """UI refresh interval from parameters."""
        return int(self.get_parameter('poll_interval_ms').value)

    def _on_service_result(self, service_key: str, future):
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self._set_feedback(f'{service_key} failed: {error}')
            return

        if result is None:
            self._set_feedback(f'{service_key} failed: no response')
            return

        prefix = 'OK' if result.success else 'FAIL'
        self._set_feedback(f'{prefix} {service_key}: {result.message}')

    def _mark_update(self, field: str):
        with self._lock:
            self._snapshot.last_update[field] = time.monotonic()

    def _set_feedback(self, message: str):
        with self._lock:
            self._snapshot.service_feedback = message

    def _time_cb(self, msg: Float32):
        with self._lock:
            self._snapshot.time_remaining = float(msg.data)
        self._mark_update('time')

    def _score_cb(self, msg: Int32):
        with self._lock:
            self._snapshot.score = int(msg.data)
        self._mark_update('score')

    def _phase_cb(self, msg: String):
        with self._lock:
            self._snapshot.phase = str(msg.data)
        self._mark_update('phase')

    def _active_cb(self, msg: Bool):
        with self._lock:
            self._snapshot.match_active = bool(msg.data)
        self._mark_update('match_active')

    def _match_ready_cb(self, msg: Bool):
        with self._lock:
            self._snapshot.match_ready = bool(msg.data)
        self._mark_update('match_ready')

    def _strategy_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        text = f"{data.get('state')} {data.get('target') or ''} load {data.get('faces')}"
        with self._lock:
            self._snapshot.strategy_state = text
        self._mark_update('strategy')

    def _recorder_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get('recording'):
            text = f"REC {str(data.get('folder', '')).rsplit('/', 1)[-1]}"
        else:
            text = f"idle (last: {data.get('last_status') or '-'})"
        text += f", {data.get('disk_free_gb', '?')} GB free"
        if data.get('warnings'):
            text += f", {len(data['warnings'])} warning(s)"
        with self._lock:
            self._snapshot.recorder_status = text
        self._mark_update('recorder')

    def _actuator_event_cb(self, msg: ActuatorEvent):
        if msg.kind not in ('job_done', 'engine'):
            return
        text = f'{msg.action}: {msg.message}' if msg.action else msg.message
        with self._lock:
            self._snapshot.last_action = text
        self._mark_update('last_action')

    def _safety_cb(self, msg: SafetyState):
        if msg.state == SafetyState.SAFE_ON:
            state = 'SAFE_ON'
        elif msg.state == SafetyState.SAFE_OFF:
            state = 'SAFE_OFF'
        elif msg.state == SafetyState.RECOVERING:
            state = 'RECOVERING'
        else:
            state = 'UNKNOWN'

        with self._lock:
            self._snapshot.safety_state = state
        self._mark_update('safety')

    def _servo_cb(self, msg: ServoState):
        with self._lock:
            self._servo_states[int(msg.servo_id)] = int(msg.state)
            self._servo_total = len(self._servo_states)
            self._servo_online = sum(1 for state in self._servo_states.values() if state == ServoState.ONLINE)
            if self._servo_total > 0:
                self._snapshot.servo_summary = f'{self._servo_online}/{self._servo_total} online'
            else:
                self._snapshot.servo_summary = 'No data'
        self._mark_update('servo')

    def _pump_cb(self, msg: PumpState):
        with self._lock:
            self._pump_states[int(msg.pump_id)] = int(msg.state)
            self._pump_total = len(self._pump_states)
            self._pump_on = sum(1 for state in self._pump_states.values() if state == PumpState.ON)
            if self._pump_total > 0:
                self._snapshot.pump_summary = f'{self._pump_on}/{self._pump_total} active'
            else:
                self._snapshot.pump_summary = 'No data'
        self._mark_update('pump')

    def _apply_stale_flags(self, snap: GuiSnapshot):
        now = time.monotonic()
        stale = self._stale_timeout_sec
        last = snap.last_update

        if now - last.get('safety', 0.0) > stale:
            snap.safety_state = f'{snap.safety_state} (stale)'
        if now - last.get('servo', 0.0) > stale:
            snap.servo_summary = f'{snap.servo_summary} (stale)'
        if now - last.get('pump', 0.0) > stale:
            snap.pump_summary = f'{snap.pump_summary} (stale)'


def format_self_test(response, error_text: str = 'no response'):
    """(ok, summary, one line per actuator) from a SelfTest response.

    A refused test (match running, already running) leaves `ok` None so it
    neither blocks nor clears arming."""
    if response is None:
        return False, f'FAILED: {error_text}', []
    if not response.names:
        return (None if response.message.startswith('refused') else False), response.message, []
    lines = []
    for i, name in enumerate(response.names):
        values = []
        for value, unit, fmt in ((response.position_deg[i], 'deg', '.0f'),
                                 (response.current_ma[i], 'mA', '.0f'),
                                 (response.temperature_c[i], 'C', '.0f'),
                                 (response.voltage_v[i], 'V', '.1f')):
            if not math.isnan(value):
                values.append(f'{value:{fmt}} {unit}')
        mark = 'OK  ' if response.ok[i] else 'FAIL'
        lines.append(f'{mark} {name}: {response.details[i]}'
                     + (f' ({", ".join(values)})' if values else ''))
    lines.sort(key=lambda line: not line.startswith('FAIL'))      # failures first
    return bool(response.success), response.message, lines


def start_executor_thread(node: Node) -> tuple[SingleThreadedExecutor, threading.Thread]:
    """Spin a node in a background thread."""
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin():
        executor.spin()

    thread = threading.Thread(target=_spin, daemon=True)
    thread.start()
    return executor, thread
