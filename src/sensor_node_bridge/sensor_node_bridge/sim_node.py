#!/usr/bin/env python3
"""Mock of can_node + STM32 sensor node at ROS topic level: speaks the spec's frames on
/can_rx/sensors, listens to /can_tx. For tests and the sim, where there is no CAN."""
from __future__ import annotations

import dataclasses
import json
import math

import rclpy
from can_interface.msg import CanFrame
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from sensor_node_bridge import codec as c

PICK_SETTLE_S = 1.0      # PICKED -> EMPTY (or reappeared)
DROP_CHECK_S = 0.5       # RELEASED -> DROP_CONFIRMED / DROP_FAILED
RESET_RELOOK_S = 1.0     # RESET_TRACKS -> spots seen again
SPOT_PERIOD = 8          # spots and free boxes every 8 cycles, about 2 Hz


class SensorNodeSim(Node):
    def __init__(self) -> None:
        super().__init__('sensor_node_sim')
        self.initial = list(self.declare_parameter('spot_states', [c.BOX_3] * c.N_SPOTS).value)
        self.held_estimate = self.declare_parameter('held_estimate', c.HELD_UNKNOWN).value
        self.fail_picks = set(self.declare_parameter('fail_picks', [-1]).value)
        self.fail_drops = self.declare_parameter('fail_drops', False).value
        # [x, y, r, ...] static obstacles, and free boxes as JSON [{id, x, y, yaw, state, opp}]
        flat = list(self.declare_parameter('obstacles', [1.5, 1.0, 0.1]).value)
        self.static_obstacles = [flat[i:i + 3] for i in range(0, len(flat) - 2, 3)]
        free = json.loads(self.declare_parameter('free_boxes', '[]').value)
        self.free_boxes = {b['id']: self.make_free_box(b) for b in free}

        self.spots = c.nominal_spots()
        self.apply_initial_states()
        self.flags = 0
        self.seq = 0
        self.last_pose_time = None
        self.mast = None                       # c.Mast
        self.scheduled: list[tuple[float, object]] = []

        self.rx = self.create_publisher(CanFrame, '/can_rx/sensors',
                                        QoSProfile(depth=300, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(CanFrame, '/can_tx', self.on_tx,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String, '/sensors_sim/inject', self.on_inject, 10)
        self.create_timer(1 / 15, self.tick)

    # ---------------------------------------------------------------- state --
    @staticmethod
    def make_free_box(d: dict) -> c.FreeBox:
        return c.FreeBox(int(d['id']), int(d.get('state', c.BOX_1)), float(d['x']), float(d['y']),
                         float(d.get('yaw', 0.0)), 0.5, bool(d.get('opp', False)))

    def apply_initial_states(self) -> None:
        for k, st in enumerate(self.initial[:c.N_SPOTS]):
            self.spots[k] = dataclasses.replace(self.spots[k], state=int(st), reappeared=False,
                                                age_s=0.5 if st != c.UNSEEN else -1.0)

    def set_spot(self, k: int, state: int, reappeared: bool = False) -> None:
        if 0 <= k < c.N_SPOTS:
            self.spots[k] = dataclasses.replace(self.spots[k], state=state, reappeared=reappeared,
                                                age_s=0.5 if state != c.UNSEEN else -1.0)
            self.emit(c.encode_spot(self.spots[k]))

    def later(self, delay_s: float, fn) -> None:
        self.scheduled.append((self.now_s() + delay_s, fn))

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def emit(self, frame: tuple[int, bytes]) -> None:
        msg = CanFrame()
        msg.id, msg.dlc = frame[0], len(frame[1])
        msg.data = list(frame[1].ljust(8, b'\0'))
        self.rx.publish(msg)

    def event(self, ev: int, arg: int = 0) -> None:
        self.emit(c.encode_event(c.Event(ev, arg, self.seq)))

    # ---------------------------------------------------------------- cycle --
    def obstacles(self) -> list[c.Obstacle]:
        out = [c.Obstacle(10 + i, c.OBSTACLE, x, y, r) for i, (x, y, r) in enumerate(self.static_obstacles)]
        if self.mast is not None and self.mast.valid:
            out.append(c.Obstacle(1, c.OPPONENT, self.mast.x, self.mast.y, 0.15))
        return out

    def tick(self) -> None:
        now = self.now_s()
        due = [fn for t, fn in self.scheduled if t <= now]
        self.scheduled = [(t, fn) for t, fn in self.scheduled if t > now]
        for fn in due:
            fn()
        no_pose = self.last_pose_time is None or now - self.last_pose_time > 2.0
        flags = self.flags | (c.NO_POSE if no_pose else 0) | (0 if self.mast and self.mast.valid else c.NO_MAST)
        obstacles = self.obstacles()
        n_boxes = sum(1 for s in self.spots.values() if c.BOX_1 <= s.state <= c.BOX_3)
        held = self.held_estimate if flags & c.HOLDING else 0
        self.emit(c.encode_heartbeat(c.Heartbeat(
            self.seq, n_boxes, len(obstacles), 0x3F, flags, held, len(self.free_boxes), 8.0)))
        for n, o in enumerate(obstacles):
            self.emit(c.encode_obstacle(n, o))
        if self.seq % SPOT_PERIOD == 0:
            for s in self.spots.values():
                self.emit(c.encode_spot(s))
            for n, b in enumerate(self.free_boxes.values()):
                self.emit(c.encode_free_box(n, b))
        self.seq = (self.seq + 1) & 255

    # ---------------------------------------------------------------- Iota -> node --
    def on_tx(self, msg: CanFrame) -> None:
        rec = c.decode(msg.id, bytes(msg.data[:msg.dlc]))
        if isinstance(rec, c.Pose):
            self.last_pose_time = self.now_s()
        elif isinstance(rec, c.Mast):
            self.mast = rec
        elif isinstance(rec, c.Command):
            self.on_command(rec)

    def on_command(self, cmd: c.Command) -> None:
        if cmd.cmd == c.CMD_PICKED:
            self.set_spot(cmd.arg, c.PICKED)
            self.later(PICK_SETTLE_S, lambda k=cmd.arg: self.finish_pick(k))
        elif cmd.cmd == c.CMD_EXPECT_HOLD:
            self.flags |= c.HOLDING | c.GRIPPER_SIDE_BLIND
            self.event(c.HOLD_STARTED, self.held_estimate)
        elif cmd.cmd == c.CMD_RELEASED:
            self.flags &= ~(c.HOLDING | c.GRIPPER_SIDE_BLIND)
            self.later(DROP_CHECK_S, lambda n=cmd.count: self.finish_drop(n))
        elif cmd.cmd == c.CMD_SET_MODE:
            self.flags = (self.flags & ~c.SMALL_ROBOT_MODE) | (c.SMALL_ROBOT_MODE if cmd.arg else 0)
        elif cmd.cmd == c.CMD_SET_TEAM:
            self.flags = (self.flags & ~c.TEAM) | (c.TEAM if cmd.arg else 0)
        elif cmd.cmd == c.CMD_RESET_TRACKS:
            for k in range(c.N_SPOTS):
                self.set_spot(k, c.UNSEEN)
            self.later(RESET_RELOOK_S, self.relook)
        elif cmd.cmd == c.CMD_SET_SPOT:
            self.set_spot(cmd.arg, cmd.state)
        elif cmd.cmd == c.CMD_FREE_BOX and self.free_boxes.pop(cmd.arg, None) is not None:
            self.event(c.FREE_BOX_REMOVED, cmd.arg)

    def relook(self) -> None:
        self.apply_initial_states()
        for s in self.spots.values():
            self.emit(c.encode_spot(s))

    def finish_pick(self, k: int) -> None:
        if k in self.fail_picks:
            self.set_spot(k, c.BOX_3, reappeared=True)
            self.event(c.BOX_REAPPEARED, k)
        else:
            self.set_spot(k, c.EMPTY)

    def finish_drop(self, count: int) -> None:
        if self.fail_drops:
            self.event(c.DROP_FAILED)
        else:
            self.event(c.DROP_CONFIRMED, count)

    # ---------------------------------------------------------------- test hook --
    def on_inject(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            if 'free_box' in d:
                box = self.make_free_box(d['free_box'])
                self.free_boxes[box.id] = box
                self.event(c.FREE_BOX_ADDED, box.id)
            elif d.get('event') == 'HOLD_LOST':
                self.flags &= ~(c.HOLDING | c.GRIPPER_SIDE_BLIND)
                self.event(c.HOLD_LOST)
            elif d.get('event') == 'SPOT_EMPTIED':
                self.set_spot(int(d['spot']), c.EMPTY)
                self.event(c.SPOT_EMPTIED, int(d['spot']))
            else:
                self.get_logger().error(f'unknown inject {msg.data!r}')
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().error(f'bad inject {msg.data!r}: {e}')


def main() -> None:
    rclpy.init()
    node = SensorNodeSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
