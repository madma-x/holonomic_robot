#!/usr/bin/env python3
"""Sensor node (STM32) <-> ROS bridge. can_node owns can0; this node speaks the frames of
docs/sensor_node_interface.md on /can_rx/sensors and /can_tx through `codec`."""
from __future__ import annotations

import json
import math

import rclpy
from can_interface.msg import CanFrame
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_hw_interfaces.msg import (FreeBox, FreeBoxArray, SensorEvent, SensorObstacle,
                                     SensorObstacleArray, SensorStatus, SpotState, SpotStateArray)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from sensor_node_bridge import codec as c

RING_POINTS = 16
STACKS = ['Y_hi_1', 'B_hi_1', 'Y_hi_2', 'B_hi_2', 'Y_lo_1', 'B_lo_1', 'Y_lo_2', 'B_lo_2', 'mid_hi', 'mid_lo']
LABELS = ['P1', 'P9', 'P3', 'P7', 'P2', 'P10', 'P4', 'P8', 'P5', 'P6']


class SensorNodeBridge(Node):
    def __init__(self) -> None:
        super().__init__('sensor_node_bridge')
        self.link_timeout = self.declare_parameter('link_timeout_s', 0.5).value
        self.inflation = self.declare_parameter('obstacle_inflation_m', 0.10).value
        self.team_override = self.declare_parameter('team', '').value
        self.declare_parameter('holding_face', 0)    # documentation: which face the spec's "gripper side" is
        self.declare_parameter('spot_names', [s[0] for s in c.SPOTS])   # documentation only
        # defaults = config/bridge.yaml (plan section 3), so a bare run maps correctly too
        self.stacks = self.declare_parameter('spot_stacks', STACKS).value
        self.labels = self.declare_parameter('spot_labels', LABELS).value

        self.state = c.SensorState()
        self.last_hb_time = None
        self.link_ok = False
        self.robot_xy = None          # (x, y, yaw) from TF, for pose frames and obstacle inflation
        self.mast = None              # (x, y, stamp seconds)
        self.team = self._normalize_team(self.team_override)
        self.spot_sig = None
        self.free_sig = None
        self.prev_ready = None
        self.prev_phase = None

        reliable = lambda depth: QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tx = self.create_publisher(CanFrame, '/can_tx', reliable(100))
        self.status_pub = self.create_publisher(SensorStatus, '/sensors/status', latched)
        self.obstacles_pub = self.create_publisher(SensorObstacleArray, '/sensors/obstacles', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/sensors/obstacle_cloud', 10)
        self.spots_pub = self.create_publisher(SpotStateArray, '/sensors/spots', 10)
        self.free_pub = self.create_publisher(FreeBoxArray, '/sensors/free_boxes', 10)
        self.events_pub = self.create_publisher(SensorEvent, '/sensors/events', reliable(50))

        self.create_subscription(CanFrame, '/can_rx/sensors', self.on_frame, reliable(300))
        self.create_subscription(Odometry, '/opponent/estimate', self.on_mast, 10)
        self.create_subscription(Bool, '/game/match_ready', self.on_ready, 10)
        self.create_subscription(String, '/game/phase', self.on_phase, 10)
        self.create_subscription(String, '/sensors/command', self.on_command, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.team_client = self.create_client(GetParameters, '/game_state_manager/get_parameters')

        self.create_timer(1 / 50, self.send_pose)
        self.create_timer(1 / 15, self.send_mast)
        self.create_timer(0.5, self.publish_spots_and_free)
        self.create_timer(0.1, self.check_link)
        self.publish_status()                     # link_ok false until the first heartbeat

    # ---------------------------------------------------------------- helpers --
    @staticmethod
    def _normalize_team(value: str) -> str:
        return {'yellow': 'yellow', 'jaune': 'yellow', 'blue': 'blue', 'bleu': 'blue'}.get(
            str(value).strip().lower(), '')

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def header(self) -> Header:
        return Header(stamp=self.get_clock().now().to_msg(), frame_id='map')

    def send(self, frame: tuple[int, bytes]) -> None:
        msg = CanFrame()
        msg.id, msg.dlc = frame[0], len(frame[1])
        msg.data = list(frame[1].ljust(8, b'\0'))
        self.tx.publish(msg)

    def stale(self) -> bool:
        return not self.link_ok or bool(self.state.heartbeat.flags & c.NO_POSE)

    # ---------------------------------------------------------------- CAN in --
    def on_frame(self, msg: CanFrame) -> None:
        data = bytes(msg.data[:msg.dlc])
        hb_version = self.state.heartbeat_version
        obstacles_version = self.state.obstacles_version
        for ev in self.state.feed(msg.id, data):
            out = SensorEvent(header=self.header(), event=ev.event, arg=ev.arg, seq=ev.seq)
            self.events_pub.publish(out)
        if self.state.heartbeat_version != hb_version:
            self.last_hb_time = self.now_s()
            self.link_ok = True
            self.publish_status()
        if self.state.obstacles_version != obstacles_version:
            self.publish_obstacles()
        spot_sig = tuple((s.state, s.reappeared) for s in self.state.spots.values())
        if spot_sig != self.spot_sig:
            self.spot_sig = spot_sig
            self.publish_spots()
        free_sig = tuple(sorted((b.id, b.state) for b in self.state.free_boxes.values()))
        if free_sig != self.free_sig:
            self.free_sig = free_sig
            self.publish_free()

    def check_link(self) -> None:
        if self.link_ok and self.now_s() - self.last_hb_time > self.link_timeout:
            self.link_ok = False
            self.get_logger().warn('no sensor node heartbeat: data marked stale')
            self.publish_status()
            self.publish_obstacles()
            self.publish_spots()
            self.publish_free()

    # ---------------------------------------------------------------- ROS out --
    def publish_status(self) -> None:
        hb, f = self.state.heartbeat, self.state.heartbeat.flags
        self.status_pub.publish(SensorStatus(
            header=self.header(), seq=hb.seq, n_boxes=hb.n_boxes, n_obstacles=hb.n_obstacles,
            sensor_ok=hb.sensor_ok, flags=f, held=hb.held, n_free_boxes=hb.n_free,
            cpu_ms=float(hb.cpu_ms), odom_seq=hb.odom_seq, link_ok=self.link_ok,
            pose_degraded=bool(f & c.POSE_DEGRADED), holding=bool(f & c.HOLDING),
            gripper_side_blind=bool(f & c.GRIPPER_SIDE_BLIND), overrun=bool(f & c.OVERRUN),
            no_mast=bool(f & c.NO_MAST), no_pose=bool(f & c.NO_POSE),
            small_robot_mode=bool(f & c.SMALL_ROBOT_MODE), team_zone2=bool(f & c.TEAM)))

    def publish_obstacles(self) -> None:
        obstacles = [] if self.stale() else self.state.obstacles
        self.obstacles_pub.publish(SensorObstacleArray(header=self.header(), obstacles=[
            SensorObstacle(id=o.id, type=o.type, x=o.x, y=o.y, r=o.r, seen=o.seen,
                           hold_s=o.hold_s) for o in obstacles]))
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(
            self.header(), self.cloud_points(obstacles)))

    def cloud_points(self, obstacles: list[c.Obstacle]) -> list[tuple[float, float, float]]:
        """A ring on each disc, plus the same ring pushed away from the robot (the sensors only
        see the near side of an object, the rest of it is behind the disc)."""
        points = []
        for o in obstacles:
            dx, dy = (o.x - self.robot_xy[0], o.y - self.robot_xy[1]) if self.robot_xy else (0.0, 0.0)
            dist = math.hypot(dx, dy)
            shifts = [(0.0, 0.0)]
            if dist > 1e-6:
                shifts.append((dx / dist * self.inflation, dy / dist * self.inflation))
            for sx, sy in shifts:
                for k in range(RING_POINTS):
                    a = 2 * math.pi * k / RING_POINTS
                    points.append((o.x + sx + o.r * math.cos(a), o.y + sy + o.r * math.sin(a), 0.0))
        return points

    def publish_spots(self) -> None:
        spots = []
        for k, s in sorted(self.state.spots.items()):
            spots.append(SpotState(index=k, name=self.stacks[k], label=self.labels[k], state=s.state,
                                   reappeared=s.reappeared, x=s.x, y=s.y, yaw=s.yaw, age_s=s.age_s))
        self.spots_pub.publish(SpotStateArray(header=self.header(), spots=spots, stale=self.stale()))

    def publish_free(self) -> None:
        boxes = [FreeBox(id=b.id, in_opponent_zone=b.in_opponent_zone, state=b.state, x=b.x, y=b.y,
                         yaw=b.yaw, age_s=b.age_s) for b in self.state.free_boxes.values()]
        self.free_pub.publish(FreeBoxArray(header=self.header(), boxes=boxes, stale=self.stale()))

    def publish_spots_and_free(self) -> None:
        self.publish_spots()
        self.publish_free()

    # ---------------------------------------------------------------- CAN out --
    def send_pose(self) -> None:
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return
        q, p = t.transform.rotation, t.transform.translation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.robot_xy = (p.x, p.y, yaw)
        self.send(c.encode_pose(c.Pose(p.x, p.y, yaw)))      # odom_seq 0, flags 0 for now

    def on_mast(self, msg: Odometry) -> None:
        stamp = msg.header.stamp
        self.mast = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     stamp.sec + stamp.nanosec * 1e-9)

    def send_mast(self) -> None:
        if self.mast is None:
            self.send(c.encode_mast(c.Mast(0.0, 0.0, 0.0, False)))
            return
        age = max(0.0, self.now_s() - self.mast[2])
        self.send(c.encode_mast(c.Mast(self.mast[0], self.mast[1], age, age < 1.0)))

    def command(self, cmd: int, arg: int = 0) -> None:
        self.send(c.encode_command(c.Command(cmd, arg)))

    def on_command(self, msg: String) -> None:
        try:
            self.send(c.encode_command_dict(json.loads(msg.data)))
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().error(f'bad /sensors/command {msg.data!r}: {e}')

    # ---------------------------------------------------------------- game state --
    def on_ready(self, msg: Bool) -> None:
        if msg.data and self.prev_ready is not True:
            self.new_match_setup()
        self.prev_ready = msg.data

    def on_phase(self, msg: String) -> None:
        phase = msg.data
        if phase != self.prev_phase:
            if phase == 'POST_MATCH':
                self.command(c.CMD_SET_MODE, 1)
            elif phase == 'SETUP':
                self.command(c.CMD_SET_MODE, 0)
                self.new_match_setup()
        self.prev_phase = phase

    def new_match_setup(self) -> None:
        """SET_TEAM then RESET_TRACKS. The team comes from the `team` parameter, else from
        game_state_manager (asked each time, the colour can change in SETUP)."""
        if self.team_override:
            self.send_team_and_reset(self.team)
        elif self.team_client.service_is_ready():
            req = GetParameters.Request(names=['team_color'])
            self.team_client.call_async(req).add_done_callback(self.on_team_reply)
        else:
            self.send_team_and_reset(self.team)

    def on_team_reply(self, future) -> None:
        try:
            self.team = self._normalize_team(future.result().values[0].string_value) or self.team
        except Exception as e:  # service died mid call: use the last known team
            self.get_logger().warn(f'team_color query failed: {e}')
        self.send_team_and_reset(self.team)

    def send_team_and_reset(self, team: str) -> None:
        if team:
            self.command(c.CMD_SET_TEAM, 1 if team == 'blue' else 0)    # yellow = zone 1
        else:
            self.get_logger().warn('team unknown: SET_TEAM not sent')
        self.command(c.CMD_RESET_TRACKS)


def main() -> None:
    rclpy.init()
    node = SensorNodeBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
