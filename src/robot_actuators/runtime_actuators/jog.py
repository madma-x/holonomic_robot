"""actuator_jog: move one Feetech actuator slowly and print position and current.

Needs feetech_node running. No move argument = print its state only.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from robot_actuators.action import MoveServo
from robot_hw_interfaces.msg import ServoState
from runtime_actuators.check import _default_config_dir
from runtime_actuators.config import Config, ConfigError, FEETECH

_STATE_NAMES = {ServoState.OFFLINE: 'OFFLINE', ServoState.ONLINE: 'ONLINE',
                ServoState.DISABLED_BY_SAFETY: 'DISABLED_BY_SAFETY'}
_PRINT_PERIOD_S = 0.2


def _format(msg: ServoState) -> str:
    return (f'{msg.position_deg:7.1f} deg  {msg.current_ma:6.0f} mA  {msg.voltage_v:4.1f} V  '
            f'{msg.temperature_c:3d} C  errors=0x{msg.error_flags:02x}  '
            f'{_STATE_NAMES.get(msg.state, "?")}')


class _Jog(Node):
    def __init__(self, servo_id: int):
        super().__init__('actuator_jog')
        self.servo_id = servo_id
        self.state: ServoState | None = None
        self._last_print = 0.0
        self.client = ActionClient(self, MoveServo, 'move_servo')
        self.create_subscription(ServoState, '/servo_state', self._on_state, 20)

    def _on_state(self, msg: ServoState) -> None:
        if msg.servo_id == self.servo_id:
            self.state = msg

    def print_feedback(self, _feedback) -> None:
        now = time.monotonic()
        if self.state is not None and now - self._last_print >= _PRINT_PERIOD_S:
            self._last_print = now
            print(f'  {_format(self.state)}', flush=True)


def _target(args, actuator, position: float) -> float | None:
    if args.pose is not None:
        return actuator.poses[args.pose]
    if args.deg is not None:
        return args.deg
    if args.delta is not None:
        return position + args.delta
    return None


def _wait_for(node: _Jog, condition, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and not condition() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    return condition()


def _run(args, actuator) -> int:
    node = _Jog(actuator.id)
    try:
        if not _wait_for(node, lambda: node.state is not None, 3.0):
            print('ERROR: no /servo_state for this servo, is feetech_node running?')
            return 1
        print(f'{actuator.name} (ID {actuator.id}): {_format(node.state)}')
        target = _target(args, actuator, node.state.position_deg)
        if target is None:
            print(f'  limits [{actuator.min_deg:g}, {actuator.max_deg:g}] deg, poses {actuator.poses}')
            return 0
        if not actuator.min_deg <= target <= actuator.max_deg:
            print(f'REFUSED: {target:.1f} deg is outside limits '
                  f'[{actuator.min_deg:g}, {actuator.max_deg:g}]')
            return 1
        if node.state.state != ServoState.ONLINE:
            print('REFUSED: servo is not online')
            return 1
        if not node.client.wait_for_server(timeout_sec=3.0):
            print('ERROR: move_servo action is not available')
            return 1

        speed = min(args.speed, actuator.max_speed_deg_s)
        print(f'moving to {target:.1f} deg at {speed:.0f} deg/s')
        goal = MoveServo.Goal(servo_id=actuator.id, target_deg=float(target), speed_deg_s=float(speed))
        sent = node.client.send_goal_async(goal, feedback_callback=node.print_feedback)
        if not _wait_for(node, sent.done, 3.0) or not sent.result().accepted:
            print('ERROR: goal refused')
            return 1
        outcome = sent.result().get_result_async()
        allowed = abs(target - node.state.position_deg) / speed + actuator.timeout_s + 2.0
        if not _wait_for(node, outcome.done, allowed):
            sent.result().cancel_goal_async()
            print('ERROR: no result before the timeout, goal cancelled')
            return 1
        result = outcome.result().result
        _wait_for(node, lambda: False, 0.15)     # let the final state arrive
        print(f'final: {_format(node.state)}')
        print(f'{"OK" if result.success else "FAILED"}: {result.message}')
        return 0 if result.success else 1
    finally:
        node.destroy_node()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('actuator', help='e.g. face1.grip_a')
    move = parser.add_mutually_exclusive_group()
    move.add_argument('--pose', help='named pose from actuators.yaml')
    move.add_argument('--deg', type=float, help='absolute angle')
    move.add_argument('--delta', type=float, help='relative angle')
    parser.add_argument('--speed', type=float, default=30.0, help='deg/s (default 30)')
    parser.add_argument('--actuators', type=Path)
    parser.add_argument('--actions', type=Path)
    args = parser.parse_args(remove_ros_args(sys.argv if argv is None else ['jog', *argv])[1:])
    if args.speed <= 0:
        parser.error('--speed must be positive')

    config_dir = _default_config_dir()
    try:
        config = Config.load(args.actuators or config_dir / 'actuators.yaml',
                             args.actions or config_dir / 'actions.yaml')
    except ConfigError as exc:
        print(f'INVALID CONFIG:\n{exc}')
        return 1
    actuator = config.actuators.get(args.actuator)
    if actuator is None or actuator.driver != FEETECH:
        feetech = sorted(n for n, a in config.actuators.items() if a.driver == FEETECH)
        print(f'ERROR: `{args.actuator}` is not a Feetech actuator. Available: {", ".join(feetech)}')
        return 1
    if args.pose is not None and args.pose not in actuator.poses:
        print(f'ERROR: no pose `{args.pose}`, available: {sorted(actuator.poses)}')
        return 1

    rclpy.init()
    try:
        return _run(args, actuator)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
