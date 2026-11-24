#!/usr/bin/env python3
"""opponent_node: the single source of the opponent's position (sim and robot).

  /scan (mast lidar, only sees the opponent's mast) + TF
      -> OpponentTracker (clusters the hits, smoothed velocity, growing
         uncertainty while unseen - same class the headless brain uses)
      -> /opponent/estimate  nav_msgs/Odometry, frame map:
             pose.position = opponent centre, twist.linear = its velocity,
             pose.covariance[0]/[7] = sigma^2, header.stamp = last sighting
             (age = now - stamp; users predict it forward by that age)
      -> /opponent_marker    MarkerArray for Nav2's opponent_layer (costmaps,
             path planning), only while seen within marker_hold_s
      -> /opponent_projection  MarkerArray for the GLOBAL costmap only: the
             area the opponent sweeps over the next projection_horizon_s
             along its velocity (oriented rectangle), painted non-lethal so
             the planner routes behind a moving opponent instead of into
             where it is heading, but can still plan if we are inside it

Users: PurePursuitController's safety filter (coarse legs and docking) and
strategy_node (slow decisions). See docs/safety_layer.md.
"""

import math

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .opponent_tracker import OpponentTracker


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class _ScanObs:
    """The few Observation fields OpponentTracker.update reads."""
    __slots__ = ('pose', 'ranges', 'angle_min', 'angle_inc', 'lidar_yaw', 'opp_xy', 'opp_est')

    def __init__(self, pose, ranges, angle_min, angle_inc, lidar_yaw, opp_xy=None):
        self.pose, self.ranges = pose, ranges
        self.angle_min, self.angle_inc, self.lidar_yaw = angle_min, angle_inc, lidar_yaw
        self.opp_xy, self.opp_est = opp_xy, None


class OpponentNode(Node):
    def __init__(self):
        super().__init__('opponent_node')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.obstacle_m = float(self.declare_parameter('obstacle_m', 0.31).value)
        self.marker_hold = float(self.declare_parameter('marker_hold_s', 0.3).value)
        use_beacon = bool(self.declare_parameter('use_beacon', False).value)
        self.proj_horizon = float(self.declare_parameter('projection_horizon_s', 1.0).value)
        self.proj_min_speed = float(self.declare_parameter('projection_min_speed_m_s', 0.15).value)
        self.proj_max_len = float(self.declare_parameter('projection_max_length_m', 1.0).value)

        self.tracker = OpponentTracker()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._scan_yaw = {}            # scan frame -> its yaw in base_frame (static, cached)
        self._last_t = None            # time of the previous update (s)
        self._seen_stamp = None        # time of the last sighting (rclpy Time)
        self._beacon_xy = None
        self._marker_key = None
        self._next_marker = 0.0
        self._proj_key = None
        self._next_proj = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_est = self.create_publisher(Odometry, '/opponent/estimate', 10)
        self.pub_marker = self.create_publisher(MarkerArray, '/opponent_marker', latched)
        self.pub_proj = self.create_publisher(MarkerArray, '/opponent_projection', latched)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        if use_beacon:
            # external beacon (sim: ground truth /opponent/odom): always "seen"
            self.create_subscription(Odometry, '/opponent/odom', self._on_beacon, 10)
        self.get_logger().info(f'opponent_node ready (beacon={"on" if use_beacon else "off"})')

    def _on_beacon(self, msg):
        self._beacon_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _lookup_scan_yaw(self, frame):
        if frame not in self._scan_yaw:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except TransformException:
                return None
            self._scan_yaw[frame] = _yaw(tf.transform.rotation)
        return self._scan_yaw[frame]

    def _on_scan(self, scan):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return
        lidar_yaw = self._lookup_scan_yaw(scan.header.frame_id)
        if lidar_yaw is None:
            return
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        dt = 0.1 if self._last_t is None else max(1e-3, t - self._last_t)
        self._last_t = t

        pose = (tf.transform.translation.x, tf.transform.translation.y, _yaw(tf.transform.rotation))
        obs = _ScanObs(pose, list(scan.ranges), scan.angle_min, scan.angle_increment, lidar_yaw,
                       opp_xy=self._beacon_xy)
        opp = self.tracker.update(obs, dt)
        if opp.visible:
            self._seen_stamp = now
        if opp.seen_ever and self._seen_stamp is not None:
            self._publish_estimate(opp)
        self._publish_marker(opp, now, t)
        self._publish_projection(opp, now, t)

    def _publish_estimate(self, opp):
        m = Odometry()
        m.header.stamp = self._seen_stamp.to_msg()
        m.header.frame_id = self.map_frame
        m.child_frame_id = 'opponent'
        m.pose.pose.position.x, m.pose.pose.position.y = float(opp.x), float(opp.y)
        m.pose.pose.orientation.w = 1.0
        var = float(min(opp.sigma, 5.0) ** 2)
        m.pose.covariance[0] = m.pose.covariance[7] = var
        m.twist.twist.linear.x, m.twist.twist.linear.y = float(opp.vx), float(opp.vy)
        self.pub_est.publish(m)

    def _publish_marker(self, opp, now, t):
        """DELETEALL + one square while recently seen. Only on change (2 cm) or a
        1 s resync: CustomObjectsLayer goes 'not current' on every message, so
        repeated identical (or empty) arrays would stall the costmap."""
        seen = opp.recent(self.marker_hold)
        key = (True, round(opp.x, 2), round(opp.y, 2)) if seen else (False,)
        if key == self._marker_key and t < self._next_marker:
            return
        self._marker_key, self._next_marker = key, t + 1.0
        arr = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.map_frame
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        if seen:
            s = self.obstacle_m
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now.to_msg()
            m.ns, m.id = 'objects', 0
            m.type, m.action = Marker.CUBE, Marker.ADD
            m.pose.position = Point(x=float(opp.x), y=float(opp.y), z=s / 2)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = s
            m.color = ColorRGBA(r=0.9, g=0.3, b=0.3, a=0.8)
            arr.markers.append(m)
        self.pub_marker.publish(arr)

    def _publish_projection(self, opp, now, t):
        """DELETEALL + one oriented rectangle covering the opponent's square
        swept along its velocity for projection_horizon_s (capped at
        projection_max_length_m), while recently seen and moving faster than
        projection_min_speed_m_s. Same change-only / 1 s resync rule as
        _publish_marker (5 cm resolution: it moves every scan otherwise)."""
        speed = math.hypot(opp.vx, opp.vy)
        active = opp.recent(self.marker_hold) and speed >= self.proj_min_speed
        if active:
            ux, uy = opp.vx / speed, opp.vy / speed
            length = min(speed * self.proj_horizon, self.proj_max_len)
            ex, ey = opp.x + ux * length, opp.y + uy * length
            key = (True, round(opp.x / 0.05), round(opp.y / 0.05), round(ex / 0.05), round(ey / 0.05))
        else:
            key = (False,)
        if key == self._proj_key and t < self._next_proj:
            return
        self._proj_key, self._next_proj = key, t + 1.0
        arr = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.map_frame
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        if active:
            s = self.obstacle_m
            yaw = math.atan2(uy, ux)
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now.to_msg()
            m.ns, m.id = 'projection', 0
            m.type, m.action = Marker.CUBE, Marker.ADD
            m.pose.position = Point(x=float(opp.x + ux * length / 2), y=float(opp.y + uy * length / 2), z=0.01)
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.scale.x, m.scale.y, m.scale.z = float(length + s), float(s), 0.02
            m.color = ColorRGBA(r=1.0, g=0.6, b=0.1, a=0.4)
            arr.markers.append(m)
        self.pub_proj.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = OpponentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
