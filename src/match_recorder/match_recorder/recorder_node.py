"""match_recorder: one complete folder per match.

Starts at arming (/game/match_ready) or match start (/game/match_active), and
stops a few seconds after the end of the full match. The folder holds the bag,
events.jsonl, ros.log, the config used, the code version and a summary.

Recording problems never affect the robot: this node only subscribes.
"""

from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from rcl_interfaces.msg import Log
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int32, String

from match_recorder.session import (
    Lifecycle, LineLog, MARKER, MatchStats, bags_without_metadata, find_repo, folder_bytes,
    folder_name, git_version, interrupted_matches, next_index, rotate_matches, write_json_atomic,
)

try:
    from robot_actuators.msg import ActuatorEvent
except ImportError:
    ActuatorEvent = None

DEFAULT_TOPICS = [
    '/tf', '/tf_static', '/odom', '/cmd_vel', '/scan', '/rosout',
    '/opponent/estimate', '/plan', '/debug/controller_plan', '/debug/lookahead_point',
    '/navigate_to_pose/_action/status', '/follow_path/_action/status',
    '/game/match_ready', '/game/match_active', '/game/time_remaining', '/game/phase', '/game/score',
    '/game/match_time', '/post_match/status', '/test_match/events',
    '/strategy/status', '/strategy/goal',
    '/safety_state', '/servo_state', '/pump_state', '/robot/load', '/actuators/events',
    '/camera/detections',
    '/sensors/status', '/sensors/events', '/sensors/spots', '/sensors/free_boxes', '/sensors/obstacles',
    '/sim/score', '/sim/true_odom', '/opponent/odom', '/sim/reset_event', '/clock',
]
DEFAULT_CONFIGS = {
    'robot_actuators': ['actuators.yaml', 'actions.yaml'],
    'feetech_node': ['feetech_config.yaml'],
    'adaptive_strategy': ['strategy.yaml', 'opponent.yaml'],
    'table_sim': ['field_2027.yaml', 'sim.yaml', 'nav2_params_sim.yaml'],
    'robot_application': ['nav2_params.yaml', 'robot_application.yaml'],
}
_LOG_LEVELS = {Log.DEBUG: 'DEBUG', Log.INFO: 'INFO', Log.WARN: 'WARN', Log.ERROR: 'ERROR',
               Log.FATAL: 'FATAL'}
_SUMMARY_PERIOD_S = 5.0
_BAG_STOP_TIMEOUT_S = 8.0
_GB = 1024.0 ** 3
_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class _Session:
    def __init__(self, path: Path, meta: dict):
        self.path, self.meta = path, meta
        self.stats = MatchStats()
        self.warnings: list[str] = []
        self.events = LineLog(path / 'events.jsonl', time.monotonic)
        self.log = LineLog(path / 'ros.log', time.monotonic)
        self.bag = None
        self.bag_log = None
        self.bag_restarts = 0
        self.bag_stopped = False
        self.match_t0 = None
        self.last_summary = 0.0
        self.strategy_key = None


class MatchRecorderNode(Node):
    def __init__(self):
        super().__init__('match_recorder')
        self.declare_parameter('root_dir', '~/matches')
        self.declare_parameter('team', 'auto')
        self.declare_parameter('scenario', '')
        self.declare_parameter('task_deadline_s', 85.0)
        self.declare_parameter('match_total_s', 100.0)
        self.declare_parameter('tail_s', 3.0)
        self.declare_parameter('max_recording_s', 900.0)
        self.declare_parameter('min_free_gb', 2.0)
        self.declare_parameter('abort_free_gb', 0.2)
        self.declare_parameter('keep_matches', 20)
        self.declare_parameter('max_bag_duration_s', 10)
        self.declare_parameter('topics', DEFAULT_TOPICS)
        self.declare_parameter('repo_dir', '')

        self._root = Path(self.get_parameter('root_dir').value).expanduser()
        self._min_free = self.get_parameter('min_free_gb').value * _GB
        self._abort_free = self.get_parameter('abort_free_gb').value * _GB
        self._keep = int(self.get_parameter('keep_matches').value)
        self._lifecycle = Lifecycle(self.get_parameter('task_deadline_s').value,
                                    self.get_parameter('match_total_s').value,
                                    self.get_parameter('tail_s').value,
                                    self.get_parameter('max_recording_s').value)
        self._ready = False
        self._active = False
        self._lock = threading.RLock()
        self._session = None
        self._last_folder = ''
        self._last_status = ''
        self._last_disk_check = 0.0

        subscriptions = ReentrantCallbackGroup()
        self.create_subscription(Bool, '/game/match_ready', self._on_ready, 10,
                                 callback_group=subscriptions)
        self.create_subscription(Bool, '/game/match_active', self._on_active, 10,
                                 callback_group=subscriptions)
        self.create_subscription(String, '/strategy/status', self._on_strategy, 10,
                                 callback_group=subscriptions)
        self.create_subscription(String, '/sim/score', self._on_sim_score, 10,
                                 callback_group=subscriptions)
        for topic, source in (('/test_match/events', 'test_match'),
                              ('/post_match/status', 'post_match')):
            self.create_subscription(
                String, topic, lambda msg, source=source: self._on_json_event(source, msg),
                QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL),
                callback_group=subscriptions)
        self.create_subscription(Int32, '/game/score', self._on_game_score, 10,
                                 callback_group=subscriptions)
        self.create_subscription(Log, '/rosout', self._on_rosout,
                                 QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE),
                                 callback_group=subscriptions)
        if ActuatorEvent is not None:
            self.create_subscription(ActuatorEvent, '/actuators/events', self._on_actuator_event,
                                     QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE),
                                     callback_group=subscriptions)
        self._team_client = self.create_client(GetParameters, '/game_state_manager/get_parameters',
                                               callback_group=subscriptions)
        self._status_pub = self.create_publisher(String, '/match_recorder/status', _LATCHED)
        control = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.1, self._tick, callback_group=control)
        self.create_timer(1.0, self._publish_status, callback_group=control)
        threading.Thread(target=self._recover_interrupted, daemon=True).start()
        self.get_logger().info(f'match_recorder ready, folder {self._root}')

    def _recover_interrupted(self) -> None:
        """After a power cut: rebuild the bag metadata and mark the match interrupted."""
        for folder in interrupted_matches(self._root):
            notes = []
            for bag in bags_without_metadata(folder):
                try:
                    done = subprocess.run(['ros2', 'bag', 'reindex', '-s', 'mcap', str(bag)],
                                          capture_output=True, text=True, timeout=300, check=False)
                    notes.append(f'{bag.name} reindexed' if done.returncode == 0
                                 else f'{bag.name} reindex failed: {done.stderr.strip()[-200:]}')
                except (OSError, subprocess.TimeoutExpired) as exc:
                    notes.append(f'{bag.name} reindex failed: {exc}')
            try:
                summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
                summary['status'] = 'interrupted'
                summary.setdefault('warnings', []).append(
                    'recording interrupted (power cut or crash); ' + ('; '.join(notes) or 'no bag to fix'))
                write_json_atomic(folder / 'summary.json', summary)
            except (OSError, ValueError) as exc:
                self.get_logger().error(f'cannot update {folder.name}: {exc}')
                continue
            self.get_logger().warn(f'recovered interrupted match {folder.name}: {"; ".join(notes)}')

    # ---------------------------------------------------------- lifecycle --

    def _on_ready(self, msg: Bool) -> None:
        self._ready = bool(msg.data)

    def _on_active(self, msg: Bool) -> None:
        self._active = bool(msg.data)

    def _tick(self) -> None:
        now = time.monotonic()
        for name, status in self._lifecycle.update(now, self._ready, self._active):
            if name == 'start':
                self._start_session()
            elif name == 'match_start':
                self._mark('match_start', now)
            elif name == 'match_end':
                self._mark('match_end', now, status)
            elif name == 'stop':
                self._stop_session(status)
        session = self._session
        if session is None:
            return
        self._watch_bag(session)
        self._watch_disk(session, now)
        if now - session.last_summary >= _SUMMARY_PERIOD_S:
            session.last_summary = now
            self._write_summary(session, 'recording')

    def _mark(self, name: str, now: float, status: str = '') -> None:
        with self._lock:
            session = self._session
            if session is None:
                return
            if name == 'match_start':
                session.match_t0 = now
                session.meta['match_started'] = datetime.now().isoformat(timespec='milliseconds')
            else:
                session.meta['match_ended'] = datetime.now().isoformat(timespec='milliseconds')
                session.meta['match_duration_s'] = round(now - session.match_t0, 3)
            self._write_event(session, {'source': 'match', 'kind': name, 'status': status})
        self.get_logger().info(f'{name} {status}'.strip())

    def _start_session(self) -> None:
        try:
            self._root.mkdir(parents=True, exist_ok=True)
            removed = rotate_matches(self._root, self._min_free, self._keep)
            free = shutil.disk_usage(self._root).free
            team = self._resolve_team()
            scenario = str(self.get_parameter('scenario').value)
            index = next_index(self._root)
            path = self._root / folder_name(datetime.now(), team, index, scenario)
            path.mkdir()
            (path / MARKER).touch()
        except OSError as exc:      # no folder: the match itself must still run
            self.get_logger().error(f'RECORDING DISABLED: {exc}')
            self._last_status = f'failed: {exc}'
            return

        meta = {'match': index, 'team': team, 'scenario': scenario,
                'armed': datetime.now().isoformat(timespec='milliseconds'),
                'host': os.uname().nodename}
        session = _Session(path, meta)
        if removed:
            session.warnings.append(f'rotated old matches: {", ".join(removed)}')
        if free < self._min_free:
            session.warnings.append(f'low disk: {free / _GB:.2f} GB free')
            self.get_logger().error(f'LOW DISK: {free / _GB:.2f} GB free for match recording')
        with self._lock:
            self._session = session
        self._last_folder = str(path)
        self._write_summary(session, 'recording')
        if free >= self._abort_free:
            self._start_bag(session, path / 'bag')
        else:
            session.warnings.append('no bag: disk full')
            self.get_logger().error('NO BAG FOR THIS MATCH: disk full')
        threading.Thread(target=self._snapshot, args=(session,), daemon=True).start()
        self.get_logger().info(f'recording match {index}: {path}')

    def _stop_session(self, status: str) -> None:
        session = self._session
        if session is None:
            return
        self._stop_bag(session)
        with self._lock:
            self._session = None
            session.events.close()
            session.log.close()
        self._write_summary(session, status)
        self._last_status = status
        self.get_logger().info(f'match folder complete ({status}): {session.path}')

    def _resolve_team(self) -> str:
        team = str(self.get_parameter('team').value)
        if team not in ('', 'auto'):
            return team
        if not self._team_client.service_is_ready():
            return 'unknown'
        done = threading.Event()
        future = self._team_client.call_async(GetParameters.Request(names=['team_color']))
        future.add_done_callback(lambda _future: done.set())
        if done.wait(0.3) and future.result() is not None and future.result().values:
            return future.result().values[0].string_value or 'unknown'
        return 'unknown'

    def _snapshot(self, session: _Session) -> None:
        """Config and code version, off the timer thread."""
        config_dir = session.path / 'config'
        copied, sources = [], []
        try:
            config_dir.mkdir()
            for package, names in DEFAULT_CONFIGS.items():
                try:
                    share = Path(get_package_share_directory(package)) / 'config'
                except PackageNotFoundError:
                    continue
                for name in names:
                    if (share / name).is_file():
                        shutil.copy2(share / name, config_dir / f'{package}__{name}')
                        copied.append(f'{package}/{name}')
                        sources.append(share / name)
            repo_dir = str(self.get_parameter('repo_dir').value)
            repo = Path(repo_dir).expanduser() if repo_dir else find_repo(sources)
            (session.path / 'version.txt').write_text(git_version(repo), encoding='utf-8')
            session.meta['config_files'] = copied
        except OSError as exc:
            session.warnings.append(f'config snapshot failed: {exc}')

    # ---------------------------------------------------------------- bag --

    def _start_bag(self, session: _Session, output: Path) -> None:
        topics = list(self.get_parameter('topics').value)
        duration = str(int(self.get_parameter('max_bag_duration_s').value))
        command = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'fastwrite',
                   '--max-bag-duration', duration, '--include-hidden-topics',
                   '--disable-keyboard-controls', '--log-level', 'warn',
                   '--node-name', f'match_bag_{os.getpid()}', '-o', str(output),
                   '--topics', *topics]
        try:
            if session.bag_log is None:
                session.bag_log = open(session.path / 'bag.log', 'ab')
            session.bag = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=session.bag_log,
                                           stderr=subprocess.STDOUT, start_new_session=True)
        except OSError as exc:
            session.bag = None
            session.warnings.append(f'bag failed to start: {exc}')
            self.get_logger().error(f'BAG FAILED TO START: {exc}')

    def _watch_bag(self, session: _Session) -> None:
        if session.bag is None or session.bag_stopped or session.bag.poll() is None:
            return
        code = session.bag.returncode
        session.bag = None
        session.bag_restarts += 1
        message = f'bag recorder exited with code {code}'
        session.warnings.append(message)
        self.get_logger().error(f'{message}, restarting into bag_{session.bag_restarts + 1}')
        if session.bag_restarts <= 3:
            self._start_bag(session, session.path / f'bag_{session.bag_restarts + 1}')

    def _stop_bag(self, session: _Session) -> None:
        session.bag_stopped = True
        process = session.bag
        if process is not None and process.poll() is None:
            for sent, wait_s in ((signal.SIGINT, _BAG_STOP_TIMEOUT_S), (signal.SIGTERM, 2.0),
                                 (signal.SIGKILL, 2.0)):
                try:
                    os.killpg(process.pid, sent)
                    process.wait(timeout=wait_s)
                    break
                except subprocess.TimeoutExpired:
                    session.warnings.append(f'bag did not stop on {sent.name}')
                except ProcessLookupError:
                    break
        session.bag = None
        if session.bag_log is not None:
            session.bag_log.close()
            session.bag_log = None

    def _watch_disk(self, session: _Session, now: float) -> None:
        if now - self._last_disk_check < 1.0:
            return
        self._last_disk_check = now
        try:
            free = shutil.disk_usage(session.path).free
        except OSError:
            return
        if free < self._abort_free and session.bag is not None and not session.bag_stopped:
            session.warnings.append(f'bag stopped: only {free / _GB:.2f} GB free')
            self.get_logger().error('DISK FULL: stopping the bag to protect the robot')
            self._stop_bag(session)

    # ------------------------------------------------------------- inputs --

    def _write_event(self, session: _Session, row: dict) -> None:
        now = time.monotonic()
        row = {'t_wall': round(time.time(), 3),
               't_match': round(now - session.match_t0, 3) if session.match_t0 is not None else None,
               **row}
        try:
            session.events.write_json(row)
        except (OSError, ValueError) as exc:
            if 'events.jsonl write failed' not in session.warnings:
                session.warnings.append('events.jsonl write failed')
                self.get_logger().error(f'events.jsonl write failed: {exc}')
            return row
        return row

    def _on_actuator_event(self, msg) -> None:
        with self._lock:
            session = self._session
            if session is None:
                return
            row = self._write_event(session, {
                'source': 'actuators', 'kind': msg.kind, 'job': msg.job_id, 'action': msg.action,
                'step': msg.step, 'actuator': msg.actuator, 'target_deg': msg.target_deg,
                'reached_deg': msg.reached_deg, 'current_ma': msg.current_ma,
                'duration_s': msg.duration_s, 'message': msg.message})
            session.stats.on_actuator_event({k: _finite(v) for k, v in row.items()})

    def _on_strategy(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            session = self._session
            if session is None:
                return
            session.stats.on_strategy(data)
            key = tuple(str(data.get(k)) for k in ('state', 'mode', 'target', 'stage', 'face', 'faces'))
            if key != session.strategy_key:
                session.strategy_key = key
                self._write_event(session, {
                    'source': 'strategy', 'kind': 'decision',
                    **{k: data.get(k) for k in ('state', 'mode', 'target', 'stage', 'face', 'faces',
                                                'time_left')}})

    def _on_json_event(self, source: str, msg: String) -> None:
        """Test-match steps and the post-match report, as they are, into events.jsonl."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            session = self._session
            if session is not None and isinstance(data, dict):
                self._write_event(session, {'source': source, 'kind': data.get('kind', source),
                                            **{k: v for k, v in data.items() if k != 'kind'}})

    def _on_sim_score(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            if self._session is not None and isinstance(data, dict) and 'score' in data:
                self._session.stats.score = data['score']

    def _on_game_score(self, msg: Int32) -> None:
        with self._lock:
            if self._session is not None and self._session.stats.score is None:
                self._session.stats.score = int(msg.data)

    def _on_rosout(self, msg: Log) -> None:
        if msg.name.startswith('match_bag_'):
            return
        with self._lock:
            session = self._session
            if session is None:
                return
            stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            text = datetime.fromtimestamp(stamp).strftime('%H:%M:%S.%f')[:-3]
            level = _LOG_LEVELS.get(msg.level, str(msg.level))
            try:
                session.log.write(f'{text} [{level}] [{msg.name}] {msg.msg}')
            except (OSError, ValueError):
                pass

    # ------------------------------------------------------------- output --

    def _write_summary(self, session: _Session, status: str) -> None:
        data = {'status': status, **session.meta, 'folder': session.path.name,
                'warnings': session.warnings, 'bag_restarts': session.bag_restarts}
        with self._lock:
            data.update(session.stats.to_dict())
        try:
            data['folder_mb'] = round(folder_bytes(session.path) / 1e6, 2)
            data['disk_free_gb'] = round(shutil.disk_usage(session.path).free / _GB, 2)
            write_json_atomic(session.path / 'summary.json', data)
        except OSError as exc:
            self.get_logger().error(f'summary write failed: {exc}')

    def _publish_status(self) -> None:
        session = self._session
        try:
            free = shutil.disk_usage(self._root if self._root.exists() else '/').free / _GB
        except OSError:
            free = -1.0
        state = self._lifecycle.state
        data = {'state': state, 'recording': session is not None,
                'folder': str(session.path) if session else self._last_folder,
                'last_status': self._last_status, 'disk_free_gb': round(free, 2),
                'warnings': list(session.warnings) if session else []}
        self._status_pub.publish(String(data=json.dumps(data)))

    def destroy_node(self):
        session = self._session
        if session is not None:
            self._stop_session('interrupted')
        super().destroy_node()


def _finite(value):
    return None if isinstance(value, float) and not math.isfinite(value) else value


def main(args=None):
    rclpy.init(args=args)
    node = MatchRecorderNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
