"""Match lifecycle, match folders, disk rotation and statistics. No ROS imports."""

from __future__ import annotations

from collections import Counter
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
from typing import Any, Callable, Iterable, Optional

MARKER = '.match_recorder'
_INDEX_RE = re.compile(r'_m(\d+)(?:_|$)')
_MAX_FAULTS = 200
_FSYNC_PERIOD_S = 1.0

IDLE, ARMED, RUNNING, POST, DONE = 'idle', 'armed', 'running', 'post_match', 'done'
COMPLETED, STOPPED_EARLY, NOT_STARTED, TIMEOUT = 'completed', 'stopped_early', 'not_started', 'timeout'


class Lifecycle:
    """When to record: from arming until shortly after the end of the whole match."""

    def __init__(self, task_deadline_s: float = 85.0, match_total_s: float = 100.0,
                 tail_s: float = 3.0, max_recording_s: float = 900.0):
        self.task_deadline_s, self.match_total_s = task_deadline_s, match_total_s
        self.tail_s, self.max_recording_s = tail_s, max_recording_s
        self.state = IDLE
        self.started_at = 0.0
        self.match_t0: Optional[float] = None
        self.stop_at = 0.0
        self.stop_status = COMPLETED

    def update(self, now: float, ready: bool, active: bool) -> list[tuple[str, str]]:
        """Returns transitions: ('start', ''), ('match_start', ''), ('match_end', status),
        ('stop', status)."""
        out: list[tuple[str, str]] = []
        if self.state in (IDLE, DONE):
            if active:
                self._begin(now, out)
                self._match_start(now, out)
            elif self.state == IDLE and ready:
                self._begin(now, out)
            elif self.state == DONE and not ready:
                self.state = IDLE
            return out
        if now - self.started_at >= self.max_recording_s:
            self._stop(TIMEOUT, out)
            return out
        if self.state == ARMED:
            if active:
                self._match_start(now, out)
            elif not ready:
                self._stop(NOT_STARTED, out)
        elif self.state == RUNNING:
            if not active:
                natural = now - self.match_t0 >= self.task_deadline_s - 1.0
                self.stop_status = COMPLETED if natural else STOPPED_EARLY
                self.stop_at = (self.match_t0 + self.match_total_s + self.tail_s
                                if natural else now + self.tail_s)
                self.state = POST
                out.append(('match_end', self.stop_status))
        elif self.state == POST:
            if active:      # a new match started before the tail ended
                self._stop(self.stop_status, out)
                self._begin(now, out)
                self._match_start(now, out)
            elif now >= self.stop_at:
                self._stop(self.stop_status, out)
        return out

    def _begin(self, now, out) -> None:
        self.state = ARMED
        self.started_at = now
        self.match_t0 = None
        self.stop_status = COMPLETED
        out.append(('start', ''))

    def _match_start(self, now, out) -> None:
        self.state = RUNNING
        self.match_t0 = now
        out.append(('match_start', ''))

    def _stop(self, status, out) -> None:
        self.state = DONE
        out.append(('stop', status))


def clean_tag(text: str) -> str:
    return re.sub(r'[^a-zA-Z0-9-]+', '-', str(text)).strip('-').lower()


def list_matches(root: Path) -> list[Path]:
    """Match folders of this recorder, oldest first. Anything unmarked is never touched."""
    if not root.is_dir():
        return []
    return sorted(p for p in root.iterdir()
                  if p.is_dir() and not p.is_symlink() and (p / MARKER).is_file())


def next_index(root: Path) -> int:
    found = [int(m.group(1)) for m in (_INDEX_RE.search(p.name) for p in list_matches(root)) if m]
    return max(found, default=0) + 1


def folder_name(when: datetime, team: str, index: int, scenario: str = '') -> str:
    name = f'{when.strftime("%Y-%m-%d_%H-%M-%S")}_{clean_tag(team) or "unknown"}_m{index:02d}'
    tag = clean_tag(scenario)
    return f'{name}_{tag}' if tag else name


def read_status(folder: Path) -> str:
    try:
        return json.loads((folder / 'summary.json').read_text()).get('status', '')
    except (OSError, ValueError):
        return ''


def interrupted_matches(root: Path) -> list[Path]:
    """Folders still marked `recording`: the robot lost power or the recorder died."""
    return [p for p in list_matches(root) if read_status(p) == 'recording']


def bags_without_metadata(folder: Path) -> list[Path]:
    """Bags cut by a power loss: their files are fine, only metadata.yaml is missing."""
    return sorted(b for b in folder.glob('bag*')
                  if b.is_dir() and not (b / 'metadata.yaml').exists() and any(b.glob('*.mcap')))


def rotate_matches(root: Path, required_free_bytes: float, keep_matches: int,
                   free_bytes: Optional[Callable[[Path], float]] = None) -> list[str]:
    """Delete old match folders until enough space is free.

    Armings that never started go first. The newest `keep_matches` real matches
    are never deleted, even if the disk stays too full.
    """
    free = free_bytes or (lambda path: shutil.disk_usage(path).free)
    if free(root) >= required_free_bytes:
        return []
    folders = list_matches(root)
    empty = [p for p in folders if read_status(p) == NOT_STARTED]
    real = [p for p in folders if p not in empty]
    removable = empty + real[:max(0, len(real) - keep_matches)]
    removed = []
    for folder in removable:
        if free(root) >= required_free_bytes:
            break
        shutil.rmtree(folder)
        removed.append(folder.name)
    return removed


def clean_json(value: Any) -> Any:
    """NaN and infinity are not valid JSON."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(k): clean_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean_json(v) for v in value]
    return value


class LineLog:
    """Append-only text log, flushed on every line and synced to disk once per second."""

    def __init__(self, path: Path, clock: Callable[[], float]):
        self._file = open(path, 'a', encoding='utf-8', buffering=1)
        self._clock = clock
        self._last_sync = clock()

    def write(self, line: str) -> None:
        if self._file.closed:
            return
        self._file.write(line + '\n')
        self._file.flush()
        now = self._clock()
        if now - self._last_sync >= _FSYNC_PERIOD_S:
            os.fsync(self._file.fileno())
            self._last_sync = now

    def write_json(self, row: dict) -> None:
        self.write(json.dumps(clean_json(row), separators=(',', ':'), ensure_ascii=False))

    def close(self) -> None:
        if not self._file.closed:
            self._file.flush()
            os.fsync(self._file.fileno())
            self._file.close()


class MatchStats:
    """Everything the summary needs, built from the event stream."""

    def __init__(self):
        self.jobs: dict[str, dict] = {}
        self.faults: list[dict] = []
        self.fault_count = 0
        self.engine_messages: list[str] = []
        self.strategy: Optional[dict] = None
        self.score: Any = None

    def on_actuator_event(self, row: dict) -> None:
        kind = row.get('kind')
        if kind == 'job_done':
            outcome = str(row.get('message', '')).split(' ')[0] or 'unknown'
            job = self.jobs.setdefault(row.get('action', ''), {
                'runs': 0, 'outcomes': Counter(), 'total_s': 0.0, 'max_s': 0.0})
            duration = row.get('duration_s')
            job['runs'] += 1
            job['outcomes'][outcome] += 1
            if isinstance(duration, (int, float)) and math.isfinite(duration):
                job['total_s'] += duration
                job['max_s'] = max(job['max_s'], duration)
        elif kind == 'step_failed':
            self.fault_count += 1
            if len(self.faults) < _MAX_FAULTS:
                self.faults.append({k: row.get(k) for k in ('t_match', 'action', 'step', 'message')})
        elif kind == 'engine':
            self.engine_messages.append(str(row.get('message', '')))

    def on_strategy(self, data: dict) -> None:
        self.strategy = {k: data.get(k) for k in ('state', 'mode', 'target', 'stage', 'faces', 'time_left')}

    def to_dict(self) -> dict:
        actions = {
            name: {
                'runs': job['runs'],
                'outcomes': dict(job['outcomes']),
                'mean_s': round(job['total_s'] / job['runs'], 3),
                'max_s': round(job['max_s'], 3),
            } for name, job in sorted(self.jobs.items())
        }
        return {
            'score': self.score,
            'actions': actions,
            'fault_count': self.fault_count,
            'faults': self.faults,
            'engine_messages': self.engine_messages[-50:],
            'final_strategy': self.strategy,
        }


def find_repo(paths: Iterable[str | Path]) -> Optional[Path]:
    """The git checkout that the (symlink-installed) config files come from."""
    for path in paths:
        try:
            current = Path(path).expanduser().resolve()
        except OSError:
            continue
        for parent in [current, *current.parents]:
            if (parent / '.git').exists():
                return parent
    return None


def git_version(repo: Optional[Path], max_diff_bytes: int = 2_000_000) -> str:
    """SHA, branch, status and uncommitted diff. Read-only: takes no git lock."""
    if repo is None:
        return 'no git checkout found\n'
    env = {**os.environ, 'GIT_OPTIONAL_LOCKS': '0'}

    def run(*args) -> str:
        command = ['git', '-c', f'safe.directory={repo}', '-C', str(repo), *args]
        try:
            done = subprocess.run(command, capture_output=True, text=True, errors='replace',
                                  timeout=10, env=env, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return f'<git failed: {exc}>\n'
        return done.stdout if done.returncode == 0 else f'<git failed: {done.stderr.strip()}>\n'

    diff = run('diff', '--no-ext-diff', 'HEAD')
    if len(diff) > max_diff_bytes:
        diff = diff[:max_diff_bytes] + f'\n<diff truncated at {max_diff_bytes} bytes>\n'
    return (f'repo: {repo}\ncommit: {run("rev-parse", "HEAD").strip()}\n'
            f'branch: {run("rev-parse", "--abbrev-ref", "HEAD").strip()}\n\n'
            f'--- status ---\n{run("status", "--short")}\n--- uncommitted diff ---\n{diff}')


def folder_bytes(folder: Path) -> int:
    total = 0
    for path in folder.rglob('*'):
        try:
            if path.is_file() and not path.is_symlink():
                total += path.stat().st_size
        except OSError:
            continue
    return total


def write_json_atomic(path: Path, data: dict) -> None:
    """A power cut leaves either the old file or the new one, never half of one."""
    temporary = path.with_suffix(path.suffix + '.tmp')
    with open(temporary, 'w', encoding='utf-8') as handle:
        json.dump(clean_json(data), handle, indent=2, ensure_ascii=False)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, path)
