"""feetech_node: ROS interface of the ST3215 servo bus (USB).

* Servo IDs, limits, speed, torque and timeouts come from robot_actuators'
  actuators.yaml.
* On each SAFE_ON edge: reinitialize every servo without moving it.
* Serves MoveServo. A move only succeeds when the servo
  reached its target; a blocked servo stops pushing and the goal aborts.
* Publishes /servo_state with position, speed, current, voltage, temperature
  and error flags.

Real bus: `pip install feetech-servo-sdk`. Without it the servos stay offline.
`mock_bus:=true` runs against a simulated bus. Register code is in st3215.py.
"""

import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from feetech_node.mock_bus import MockBus
from feetech_node.st3215 import NullBus, SdkBus, St3215Driver, deg_to_steps
from robot_actuators.action import MoveServo
from robot_hw_interfaces.msg import SafetyState, ServoState
from runtime_actuators.config import Config, FEETECH

_SAFETY_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
_POLL_S = 0.02


class FeetechNode(Node):
    def __init__(self):
        super().__init__('feetech_node')

        config_dir = os.path.join(get_package_share_directory('robot_actuators'), 'config')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 1000000)
        self.declare_parameter('servo_state_hz', 20.0)
        self.declare_parameter('safety_timeout_sec', 2.0)
        self.declare_parameter('discovery_delay_ms', 500)
        self.declare_parameter('per_servo_delay_ms', 150)
        self.declare_parameter('actuators_file', os.path.join(config_dir, 'actuators.yaml'))
        self.declare_parameter('actions_file', os.path.join(config_dir, 'actions.yaml'))
        self.declare_parameter('mock_bus', False)
        self.declare_parameter('mock_contacts', '')     # "id:deg:mA,id:deg:mA"

        self._safety_timeout = self.get_parameter('safety_timeout_sec').value
        self._discovery_delay = self.get_parameter('discovery_delay_ms').value / 1000.0
        self._per_servo_delay = self.get_parameter('per_servo_delay_ms').value / 1000.0

        config = Config.load(self.get_parameter('actuators_file').value,
                             self.get_parameter('actions_file').value)
        actuators = [a for a in config.actuators.values() if a.driver == FEETECH]
        self._driver = St3215Driver(actuators, self._open_bus(actuators))

        self._system_safe = False
        self._last_safety_stamp = time.monotonic()
        self._safety_lock = threading.Lock()
        self._discovery_generation = 0
        self._safety_disabled: set[int] = set()
        self._busy: set[int] = set()
        self._busy_lock = threading.Lock()

        # Separate groups: a running move must never delay safety or telemetry.
        safety_group = MutuallyExclusiveCallbackGroup()
        state_group = MutuallyExclusiveCallbackGroup()
        action_group = ReentrantCallbackGroup()

        self._safety_sub = self.create_subscription(
            SafetyState, '/safety_state', self._safety_cb, _SAFETY_QOS,
            callback_group=safety_group,
        )
        self._watchdog_timer = self.create_timer(
            0.1, self._safety_watchdog, callback_group=safety_group)
        self._state_pub = self.create_publisher(ServoState, '/servo_state', 10)
        self._state_timer = self.create_timer(
            1.0 / self.get_parameter('servo_state_hz').value,
            self._publish_servo_states, callback_group=state_group)

        self._move_server = ActionServer(
            self, MoveServo, 'move_servo',
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            execute_callback=self._move_execute_cb,
            callback_group=action_group,
        )
        names = ', '.join(f'{a.name}={a.id}' for a in actuators)
        self.get_logger().info(f'feetech_node ready: {names}')

    def _open_bus(self, actuators):
        if self.get_parameter('mock_bus').value:
            bus = MockBus({a.id: deg_to_steps((a.min_deg + a.max_deg) / 2.0) for a in actuators})
            for item in filter(None, self.get_parameter('mock_contacts').value.split(',')):
                servo_id, deg, current = item.split(':')
                bus.set_contact(int(servo_id), float(deg), float(current))
            self.get_logger().warn('MOCK BUS: no real servo is connected.')
            return bus
        port = self.get_parameter('port').value
        baud = self.get_parameter('baud_rate').value
        try:
            bus = SdkBus(port, baud)
        except ImportError:
            self.get_logger().error('feetech-servo-sdk is not installed: all servos stay offline.')
            return NullBus()
        except OSError as exc:
            self.get_logger().error(f'{exc}: all servos stay offline.')
            return NullBus()
        self.get_logger().info(f'Feetech bus {port} at {baud} baud.')
        return bus

    # ----------------------------------------------------------- Safety --

    def _safety_cb(self, msg: SafetyState):
        safe = msg.state == SafetyState.SAFE_ON
        with self._safety_lock:
            self._last_safety_stamp = time.monotonic()
            previous = self._system_safe
            self._system_safe = safe
            if safe and not previous:
                self._discovery_generation += 1
                generation = self._discovery_generation
        if previous and not safe:
            self.get_logger().warn('Safety SAFE_OFF: disabling all servo torque.')
            self._on_safety_lost()
        elif safe and not previous:
            self.get_logger().info('Safety SAFE_ON: reinitializing servos.')
            threading.Thread(target=self._discover_servos, args=(generation,), daemon=True).start()

    def _safety_watchdog(self):
        with self._safety_lock:
            age = time.monotonic() - self._last_safety_stamp
            expired = self._system_safe and age > self._safety_timeout
            if expired:
                self._system_safe = False
        if expired:
            self.get_logger().warn(f'Safety watchdog timeout ({age:.2f} s): cutting torque.')
            self._on_safety_lost()

    def _on_safety_lost(self):
        with self._safety_lock:
            self._discovery_generation += 1
            self._safety_disabled |= {
                sid for sid, runtime in self._driver.servos.items() if runtime.online}
        self._driver.disable_all()

    def _discover_servos(self, generation: int):
        time.sleep(self._discovery_delay)
        for servo_id, runtime in self._driver.servos.items():
            time.sleep(self._per_servo_delay)
            with self._safety_lock:
                if generation != self._discovery_generation or not self._system_safe:
                    return
            ok, message = self._driver.init_servo(servo_id)
            with self._safety_lock:
                self._safety_disabled.discard(servo_id)
            text = f'{runtime.actuator.name} (ID {servo_id}): {message}'
            if not ok or 'WARNING' in message:
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)

    def _is_safe(self) -> bool:
        with self._safety_lock:
            return self._system_safe

    # ---------------------------------------------------- State publisher --

    def _publish_servo_states(self):
        for servo_id, runtime in self._driver.servos.items():
            if runtime.online:
                self._driver.read(servo_id)
            with self._safety_lock:
                disabled = servo_id in self._safety_disabled
            msg = ServoState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.servo_id = servo_id
            msg.state = (ServoState.DISABLED_BY_SAFETY if disabled
                         else ServoState.ONLINE if runtime.online else ServoState.OFFLINE)
            msg.torque_enabled = runtime.torque_enabled
            telemetry = runtime.telemetry
            if telemetry is not None:
                msg.position_deg = float(telemetry.position_deg)
                msg.speed_deg_s = float(telemetry.speed_deg_s)
                msg.current_ma = float(telemetry.current_ma)
                msg.voltage_v = float(telemetry.voltage_v)
                msg.temperature_c = telemetry.temperature_c
                msg.error_flags = telemetry.status
                msg.moving = telemetry.moving
            self._state_pub.publish(msg)

    # ------------------------------------------------------------ Actions --

    def _goal_cb(self, goal_request):
        if goal_request.servo_id not in self._driver.servos:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _move_execute_cb(self, goal_handle: ServerGoalHandle):
        return self._execute_move(goal_handle, MoveServo.Result, MoveServo.Feedback)

    def _execute_move(self, goal_handle: ServerGoalHandle, result_cls, feedback_cls):
        goal = goal_handle.request
        servo_id = goal.servo_id
        result = result_cls()
        with self._busy_lock:
            if servo_id in self._busy:
                return self._abort(goal_handle, result, f'Servo {servo_id} is already moving.')
            self._busy.add(servo_id)
        try:
            return self._run_move(goal_handle, goal, result, feedback_cls())
        finally:
            with self._busy_lock:
                self._busy.discard(servo_id)

    def _run_move(self, goal_handle, goal, result, feedback):
        servo_id = goal.servo_id
        if not self._is_safe():
            return self._abort(goal_handle, result, 'System not safe.')
        move, message = self._driver.begin_move(servo_id, goal.target_deg, goal.speed_deg_s)
        if move is None:
            return self._abort(goal_handle, result, message)

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self._driver.hold(servo_id)
                goal_handle.canceled()
                result.success = False
                result.message = 'Cancelled.'
                return result
            if not self._is_safe():
                return self._abort(goal_handle, result, 'Safety cut during move.')
            status = self._driver.poll_move(move)
            if status.telemetry is not None:
                feedback.current_deg = float(status.telemetry.position_deg)
                goal_handle.publish_feedback(feedback)
            if status.done:
                result.final_deg = float(status.final_deg)
                if not status.success:
                    self.get_logger().error(status.message)
                    return self._abort(goal_handle, result, status.message)
                result.success = True
                result.message = status.message
                goal_handle.succeed()
                return result
            time.sleep(_POLL_S)
        return self._abort(goal_handle, result, 'Shutting down.')

    @staticmethod
    def _abort(goal_handle, result, message: str):
        result.success = False
        result.message = message
        goal_handle.abort()
        return result

    # ------------------------------------------------------------ Cleanup --

    def destroy_node(self):
        self._driver.disable_all()
        self._driver.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FeetechNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
