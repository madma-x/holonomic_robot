"""Match clock and game state.

The match lasts `match_total_sec` (100 s). Tasks end at `match_duration_sec`
(85 s, when the small robots come out): /game/match_active and
/game/time_remaining follow that task window, so strategy_node and
match_recorder keep their 85 s clock. From 85 s /game/phase is POST_MATCH
(post_match_node runs egg, launcher, release_all), at 100 s it is FINISHED.

At 100 s, or on /game/stop_match, every pump is turned off here directly on
/pump_cmd, independent of the action engine, so a stuck job cannot keep one on.
/game/match_time is the time since the start (-1 before).
"""

from enum import Enum
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from robot_hw_interfaces.msg import PumpCommand
from std_msgs.msg import Bool, Float32, Int32, String
from std_srvs.srv import SetBool, Trigger


class GamePhase(Enum):
    """Game phases based on remaining time."""
    SETUP = 0
    EARLY = 1
    MID = 2
    LATE = 3
    ENDGAME = 4
    POST_MATCH = 5      # task deadline passed, the robot may still act in its start zone
    FINISHED = 6        # match over: pumps off, the action engine refuses jobs


class GameStateManager(Node):
    def __init__(self):
        super().__init__('game_state_manager')

        self.declare_parameter('match_duration_sec', 85.0)    # task deadline
        self.declare_parameter('match_total_sec', 100.0)      # match end: pumps off
        self.declare_parameter('pump_ids', [1, 2, 3])
        self.declare_parameter('pump_off_repeat_sec', 1.0)    # resend "off" this long
        self.declare_parameter('early_phase_threshold', 60.0)
        self.declare_parameter('mid_phase_threshold', 30.0)
        self.declare_parameter('late_phase_threshold', 10.0)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('team_color', 'blue')
        for team in ('blue', 'yellow'):
            for axis in ('x', 'y', 'theta'):
                self.declare_parameter(f'{team}_initial_pose_{axis}', 0.0)

        self.match_duration = self.get_parameter('match_duration_sec').value
        self.match_total = max(self.match_duration, self.get_parameter('match_total_sec').value)
        self._pump_ids = [int(i) for i in self.get_parameter('pump_ids').value]
        self._pump_off_repeat = self.get_parameter('pump_off_repeat_sec').value
        self._pump_off_until = 0.0
        self.early_threshold = self.get_parameter('early_phase_threshold').value
        self.mid_threshold = self.get_parameter('mid_phase_threshold').value
        self.late_threshold = self.get_parameter('late_phase_threshold').value

        self.match_started = False
        self.match_start_time = None
        self.current_score = 0
        self.current_phase = GamePhase.SETUP
        self._match_end_processed = False

        self.time_remaining_pub = self.create_publisher(Float32, '/game/time_remaining', 10)
        self.score_pub = self.create_publisher(Int32, '/game/score', 10)
        self.phase_pub = self.create_publisher(String, '/game/phase', 10)
        self.match_active_pub = self.create_publisher(Bool, '/game/match_active', 10)
        self.match_time_pub = self.create_publisher(Float32, '/game/match_time', 10)
        self.pump_pub = self.create_publisher(PumpCommand, '/pump_cmd', 10)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        self.create_service(Trigger, '/game/start_match', self.start_match_callback)
        self.create_service(Trigger, '/game/stop_match', self.stop_match_callback)
        self.create_service(Trigger, '/game/reset_match', self.reset_match_callback)
        self.create_service(Trigger, '/game/reset_pose', self.reset_pose_callback)
        self.create_service(SetBool, '/game/add_score', self.add_score_callback)

        self.create_timer(0.1, self.update_game_state)
        self.create_timer(0.1, self._repeat_pump_off)
        self.create_timer(0.5, self.publish_state)
        self.add_on_set_parameters_callback(self._on_parameters_changed)
        self.get_logger().info('Game state manager initialized')

        if self.get_parameter('auto_start').value:
            self.start_match()

    # ----------------------------------------------------------- services --

    def start_match_callback(self, _request, response):
        if self.match_started:
            response.success = True
            response.message = 'Match already active'
            self.get_logger().info('Ignoring duplicate /game/start_match while match is active')
            return response
        self.start_match()
        response.success = True
        response.message = (f'Match started - tasks {self.match_duration:.0f} s, '
                            f'match {self.match_total:.0f} s')
        return response

    def stop_match_callback(self, _request, response):
        self._stop_match_state(mark_finished=True)
        self._cut_pumps('match stopped')
        response.success = True
        response.message = f'Match stopped - Final score: {self.current_score}'
        self.get_logger().info(response.message)
        return response

    def reset_match_callback(self, _request, response):
        self._stop_match_state(mark_finished=False)
        self.current_score = 0
        self.current_phase = GamePhase.SETUP
        self.publish_state()
        response.success = True
        response.message = 'Match state reset to SETUP'
        self.get_logger().info(response.message)
        return response

    def add_score_callback(self, request, response):
        points = 10 if request.data else 5
        self.current_score += points
        response.success = True
        response.message = f'Added {points} points - Total: {self.current_score}'
        self.get_logger().info(response.message)
        return response

    def reset_pose_callback(self, _request, response):
        """Publish the team-color-specific initial pose without affecting match state."""
        pose = self._publish_initial_pose()
        response.success = True
        response.message = (f'Reset pose published for {pose["team_color"]}: '
                            f'x={pose["x"]:.3f}, y={pose["y"]:.3f}, theta={pose["theta"]:.3f}')
        return response

    # -------------------------------------------------------------- state --

    def start_match(self):
        self.match_started = True
        self._match_end_processed = False
        self.match_start_time = time.time()
        self.current_score = 0
        self.current_phase = GamePhase.EARLY
        self.get_logger().info(f'Match started! Tasks until {self.match_duration:.0f} s, '
                               f'match ends at {self.match_total:.0f} s')
        self.publish_state()

    def _stop_match_state(self, mark_finished: bool):
        self.match_started = False
        self.match_start_time = None
        self._match_end_processed = True
        self.current_phase = GamePhase.FINISHED if mark_finished else GamePhase.SETUP
        self.publish_state()

    def _cut_pumps(self, why: str):
        """Pumps off, resent for a moment in case one message is lost."""
        self._pump_off_until = time.monotonic() + self._pump_off_repeat
        self._send_pumps_off()
        self.get_logger().warn(f'{why}: all pumps off ({self._pump_ids})')

    def _send_pumps_off(self):
        for pump_id in self._pump_ids:
            msg = PumpCommand(pump_id=pump_id, enable=False)
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pump_pub.publish(msg)

    def _repeat_pump_off(self):
        if time.monotonic() < self._pump_off_until:
            self._send_pumps_off()

    def _normalize_team_color(self, value) -> str:
        normalized = str(value).strip().lower()
        return normalized if normalized in ('blue', 'yellow') else 'blue'

    def _publish_initial_pose(self) -> dict:
        team = self._normalize_team_color(self.get_parameter('team_color').value)
        pose = {'team_color': team,
                **{axis: float(self.get_parameter(f'{team}_initial_pose_{axis}').value)
                   for axis in ('x', 'y', 'theta')}}
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = pose['x']
        msg.pose.pose.position.y = pose['y']
        msg.pose.pose.orientation.z = math.sin(pose['theta'] / 2.0)
        msg.pose.pose.orientation.w = math.cos(pose['theta'] / 2.0)
        msg.pose.covariance[0] = 0.000025
        msg.pose.covariance[7] = 0.000025
        msg.pose.covariance[35] = 0.0003
        self.initial_pose_pub.publish(msg)
        self.get_logger().info(f'Published initial pose for {team}: '
                               f'x={pose["x"]:.3f}, y={pose["y"]:.3f}, theta={pose["theta"]:.3f}')
        return pose

    def _on_parameters_changed(self, params):
        for param in params:
            if param.name == 'team_color' and self.match_started:
                return SetParametersResult(successful=False,
                                           reason='team_color cannot change while match is active')
        return SetParametersResult(successful=True)

    def update_game_state(self):
        if not self.match_started:
            return
        time_remaining = self.get_time_remaining()
        elapsed = self.get_match_time()
        old_phase = self.current_phase
        if elapsed >= self.match_total:
            if not self._match_end_processed:
                self._stop_match_state(mark_finished=True)
                self._cut_pumps(f'match end ({self.match_total:.0f} s)')
                self.get_logger().info(f'Match finished! Final score: {self.current_score}')
            return
        elif time_remaining <= 0:
            self.current_phase = GamePhase.POST_MATCH
        elif time_remaining < self.late_threshold:
            self.current_phase = GamePhase.ENDGAME
        elif time_remaining < self.mid_threshold:
            self.current_phase = GamePhase.LATE
        elif time_remaining < self.early_threshold:
            self.current_phase = GamePhase.MID
        else:
            self.current_phase = GamePhase.EARLY
        if old_phase != self.current_phase:
            self.get_logger().info(f'Phase transition: {old_phase.name} -> {self.current_phase.name} '
                                   f'(t = {elapsed:.1f} s)')
            self.publish_state()

    def get_match_time(self) -> float:
        """Seconds since the start, -1 when no match is running."""
        if not self.match_started or self.match_start_time is None:
            return -1.0
        return time.time() - self.match_start_time

    def get_time_remaining(self) -> float:
        """Until the task deadline (85 s), the clock the strategy plays with."""
        if not self.match_started or self.match_start_time is None:
            return self.match_duration
        return max(0.0, self.match_duration - self.get_match_time())

    def task_window_active(self) -> bool:
        return self.match_started and self.get_match_time() < self.match_duration

    def publish_state(self):
        self.time_remaining_pub.publish(Float32(data=float(self.get_time_remaining())))
        self.score_pub.publish(Int32(data=self.current_score))
        self.phase_pub.publish(String(data=self.current_phase.name))
        self.match_active_pub.publish(Bool(data=self.task_window_active()))
        self.match_time_pub.publish(Float32(data=float(self.get_match_time())))


def main(args=None):
    rclpy.init(args=args)
    node = GameStateManager()
    executor = MultiThreadedExecutor(num_threads=2)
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
