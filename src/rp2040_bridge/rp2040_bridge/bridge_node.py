"""ROS 2 wrapper around BridgeCore: serial thread, topics, start-cord service call."""

from __future__ import annotations

import json
import math
import os
import queue
import threading
import time
from typing import Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_hw_interfaces.msg import PumpCommand, PumpState, PwmServoCommand, SafetyState
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from . import protocol as p
from .core import BridgeCore, load_settings

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

# Same QoS as the consumers (action engine, feetech_node).
_SAFETY_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
_LATCHED_QOS = _SAFETY_QOS
_PROCESS_HZ = 50.0     # = RP2040 STATUS rate; a faster rclpy timer only costs CPU
_RECONNECT_S = 1.0


class Rp2040BridgeNode(Node):
    """Owns the serial port; publishes safety/pump/cord/pose topics."""

    def __init__(self) -> None:
        super().__init__('rp2040_bridge')
        share = get_package_share_directory('rp2040_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('actuators_file', os.path.join(
            get_package_share_directory('robot_actuators'), 'config', 'actuators.yaml'))
        self.declare_parameter('bridge_file', os.path.join(share, 'config', 'bridge.yaml'))
        bridge_file = self.get_parameter('bridge_file').value
        self._settings = load_settings(bridge_file, self.get_parameter('actuators_file').value)
        with open(bridge_file) as f:
            safety_hz = float((yaml.safe_load(f) or {}).get('safety_publish_hz', 20.0))
        self._core = BridgeCore(self._settings, self._write)

        self._port = str(self.get_parameter('port').value)
        self._baud = int(self.get_parameter('baudrate').value)
        self._serial = None
        self._rx: queue.Queue = queue.Queue()
        self._running = True
        self._last_cord: Optional[bool] = None
        self._count_t = time.monotonic()
        self._rates = (0.0, 0.0)
        self._pose_count = 0

        self._safety_pub = self.create_publisher(SafetyState, '/safety_state', _SAFETY_QOS)
        self._pump_pub = self.create_publisher(PumpState, '/pump_state', 10)
        self._cord_pub = self.create_publisher(Bool, '/start_cord', _LATCHED_QOS)
        self._status_pub = self.create_publisher(String, '/rp2040/status', _LATCHED_QOS)
        self._pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/lighthouse/pose', 10)
        self.create_subscription(PumpCommand, '/pump_cmd', self._on_pump_cmd, 10)
        self.create_subscription(PwmServoCommand, '/pwm_servo_cmd', self._on_pwm_cmd, 10)
        self.create_subscription(Bool, '/game/match_ready', self._on_ready, 10)
        self.create_subscription(Bool, '/game/match_active', self._on_active, 10)
        self.create_subscription(String, '/game/phase', self._on_phase, 10)
        self.create_subscription(Float32, '/game/match_time', self._on_match_time, 10)
        self._start_client = self.create_client(Trigger, '/game/start_match')
        self._ready = False
        self._active = False

        self.create_timer(1.0 / _PROCESS_HZ, self._process)
        self.create_timer(1.0 / safety_hz, self._publish_safety)
        self.create_timer(0.2, self._publish_pumps)
        self.create_timer(1.0, self._publish_status)
        self._thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f'rp2040_bridge on {self._port} @ {self._baud}')

    # ------------------------------------------------------------- serial --

    def _serial_loop(self) -> None:
        """Reader thread: (re)open the port, push received bytes to the queue."""
        while self._running:
            if self._serial is None:
                try:
                    self._serial = serial.Serial(self._port, self._baud, timeout=0.02,
                                                 write_timeout=0.1)
                    self._rx.put(None)  # tells the main thread: new link
                except (OSError, serial.SerialException):
                    time.sleep(_RECONNECT_S)
                    continue
            try:
                data = self._serial.read(512)
                if data:
                    self._rx.put(data)
            except (OSError, serial.SerialException):
                self._close_serial()
                time.sleep(_RECONNECT_S)

    def _close_serial(self) -> None:
        ser, self._serial = self._serial, None
        if ser is not None:
            try:
                ser.close()
            except (OSError, serial.SerialException):
                pass

    def _write(self, frame: bytes) -> None:
        ser = self._serial
        if ser is None:
            return
        try:
            ser.write(frame)
        except (OSError, serial.SerialException):
            self._close_serial()

    # ------------------------------------------------------------ main loop --

    def _process(self) -> None:
        now = time.monotonic()
        while True:
            try:
                data = self._rx.get_nowait()
            except queue.Empty:
                break
            if data is None:
                self._core.reset_link()
                self.get_logger().info('serial port opened')
                continue
            for msg in self._core.on_bytes(data, now):
                self._handle(msg)
        self._core.tick(now)
        self._core.set_match_state(self._ready, self._active)
        if self._core.pop_start_request():
            self._call_start_match()
        cord = self._core.cord_inserted if self._core.status is not None else None
        if cord is not None and cord != self._last_cord:
            self._last_cord = cord
            self._cord_pub.publish(Bool(data=cord))

    def _handle(self, msg: p.Message) -> None:
        log = self.get_logger()
        if isinstance(msg, p.Log):
            log.info(f'[rp2040] {msg.text}')
        elif isinstance(msg, p.Ack):
            if not msg.ok:
                log.warn(f'RP2040 refused command (seq {msg.acked_seq}), see its log')
        elif isinstance(msg, p.Event):
            log.info(f'RP2040 event {msg.kind} value {msg.value}')
        elif isinstance(msg, p.Pose):
            self._publish_pose(msg)

    def _call_start_match(self) -> None:
        if not self._start_client.wait_for_service(timeout_sec=0.0):
            self.get_logger().warn('Start cord pulled but /game/start_match is unavailable')
            return
        self.get_logger().info('Start cord pulled: requesting match start')
        fut = self._start_client.call_async(Trigger.Request())
        fut.add_done_callback(self._on_start_response)

    def _on_start_response(self, fut) -> None:
        res = fut.result()
        if res is not None and res.success:
            self.get_logger().info(f'Match start accepted: {res.message}')
        else:
            self.get_logger().warn(f'Match start rejected: {res.message if res else "no reply"}')

    # ----------------------------------------------------------- callbacks --

    def _on_pump_cmd(self, msg: PumpCommand) -> None:
        if not self._core.set_pump(msg.pump_id, msg.enable):
            self.get_logger().warn(f'Unknown pump_id {msg.pump_id}')

    def _on_pwm_cmd(self, msg: PwmServoCommand) -> None:
        if not self._core.set_pwm(msg.channel, msg.enable, msg.target_deg):
            self.get_logger().warn(f'Unknown PWM channel {msg.channel}')

    def _on_ready(self, msg: Bool) -> None:
        self._ready = bool(msg.data)

    def _on_phase(self, msg: String) -> None:
        self._core.set_phase(msg.data)

    def _on_match_time(self, msg: Float32) -> None:
        self._core.set_match_time(msg.data, time.monotonic())

    def _on_active(self, msg: Bool) -> None:
        self._active = bool(msg.data)

    # ----------------------------------------------------------- publishers --

    def _publish_safety(self) -> None:
        """SAFE_ON/SAFE_OFF from the power state; nothing while the link is down."""
        if not self._core.link_up(time.monotonic()):
            return
        msg = SafetyState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = SafetyState.SAFE_ON if self._core.power_on else SafetyState.SAFE_OFF
        self._safety_pub.publish(msg)

    def _publish_pumps(self) -> None:
        if not self._core.link_up(time.monotonic()):
            return
        mask = self._core.pump_mask
        for pump_id in self._settings.pump_pins:
            msg = PumpState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pump_id = pump_id
            if not self._core.power_on:
                msg.state = PumpState.DISABLED_BY_SAFETY
            else:
                msg.state = PumpState.ON if mask & (1 << pump_id) else PumpState.OFF
            self._pump_pub.publish(msg)

    def _publish_pose(self, pose: p.Pose) -> None:
        self._pose_count += 1
        host_s = self._core.pose_host_s
        age = max(0.0, time.monotonic() - host_s) if host_s is not None else 0.0
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = (self.get_clock().now() - Duration(seconds=age)).to_msg()
        msg.pose.pose.position.x = float(pose.x)
        msg.pose.pose.position.y = float(pose.y)
        msg.pose.pose.orientation.z = math.sin(pose.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(pose.yaw / 2.0)
        bad = 1.0 - min(1.0, max(0.0, pose.quality))
        var_xy = (0.005 + 0.2 * bad) ** 2
        var_yaw = (0.01 + 0.3 * bad) ** 2
        cov = [0.0] * 36
        cov[0] = cov[7] = var_xy
        cov[14] = cov[21] = cov[28] = 1e3  # z, roll, pitch unobserved
        cov[35] = var_yaw
        msg.pose.covariance = cov
        self._pose_pub.publish(msg)

    def _publish_status(self) -> None:
        now = time.monotonic()
        dt = max(now - self._count_t, 1e-6)
        self._count_t = now
        pose_rate = self._pose_count / dt
        self._pose_count = 0
        core, st = self._core, self._core.status
        info = {
            'link': core.link_up(now),
            'port': self._port,
            'serial_open': self._serial is not None,
            'status_age_s': core.status_age(now),
            'status_hz': round(core.status_rate(), 1),
            'pose_hz': round(pose_rate, 1),
            'rx_frames': core.rx_frames,
            'crc_errors': core.crc_errors,
            'i2c_errors': st.i2c_errors if st else None,
            'clock_offset_s': round(core.clock.offset, 6) if core.clock.valid else None,
            'config_ok': core.config_ok,
            'power_on': core.power_on if st else None,
            'cord_inserted': core.cord_inserted if st else None,
        }
        self._status_pub.publish(String(data=json.dumps(info)))

    def destroy_node(self) -> bool:
        self._running = False
        self._close_serial()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Rp2040BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
