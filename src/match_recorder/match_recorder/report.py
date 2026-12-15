"""match_report: read a match folder, no ROS needed.

  ros2 run match_recorder match_report ~/matches/<folder>
  ros2 run match_recorder match_report --last --timeline
  ros2 run match_recorder match_report <folder> --faults
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from match_recorder.session import list_matches

_TIMELINE_KINDS = {'match_start', 'match_end', 'decision', 'job_started', 'step_failed', 'event',
                   'cleanup', 'job_done', 'engine'}


def read_events(folder: Path) -> list[dict]:
    """A power cut may leave a torn last line: it is skipped."""
    path = folder / 'events.jsonl'
    if not path.is_file():
        return []
    rows = []
    for line in path.read_text(encoding='utf-8', errors='replace').splitlines():
        try:
            rows.append(json.loads(line))
        except ValueError:
            continue
    return rows


def read_summary(folder: Path) -> dict:
    try:
        return json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def _time(row: dict) -> str:
    value = row.get('t_match')
    return f'{value:7.2f}' if isinstance(value, (int, float)) else '   arm '


def format_row(row: dict) -> str:
    kind = row.get('kind', '')
    if row.get('source') == 'strategy':
        target = row.get('target') or '-'
        text = (f'{row.get("state")} target={target} stage={row.get("stage")} '
                f'face={row.get("face")} load={row.get("faces")}')
    elif row.get('source') == 'match':
        text = row.get('status', '')
    else:
        text = ' '.join(str(x) for x in (row.get('action'), row.get('step'), row.get('message')) if x)
    return f'{_time(row)}  {kind:<12} {text}'


def format_report(folder: Path, timeline: bool = False, faults_only: bool = False) -> str:
    summary = read_summary(folder)
    events = read_events(folder)
    lines = [f'Match: {folder.name}']
    if not summary:
        lines.append('WARNING: no readable summary.json, the recording was probably interrupted')
    else:
        lines.append(f'Status: {summary.get("status")}  team: {summary.get("team")}  '
                     f'duration: {summary.get("match_duration_s", "-")} s  '
                     f'score: {summary.get("score")}')
        lines.append(f'Size: {summary.get("folder_mb", "?")} MB  faults: '
                     f'{summary.get("fault_count", 0)}  events: {len(events)}')
        final = summary.get('final_strategy') or {}
        if final:
            lines.append(f'Final strategy: {final.get("state")} load={final.get("faces")}')
        for warning in summary.get('warnings', []):
            lines.append(f'WARNING: {warning}')
    bags = sorted(p.name for p in folder.glob('bag*') if p.is_dir())
    lines.append(f'Bag: {", ".join(bags) if bags else "none"}')

    if not faults_only and summary.get('actions'):
        lines.extend(['', f'{"action":<22}{"runs":>5}{"mean s":>9}{"max s":>9}  outcomes'])
        for name, data in summary['actions'].items():
            outcomes = ', '.join(f'{k} {v}' for k, v in sorted(data['outcomes'].items()))
            lines.append(f'{name:<22}{data["runs"]:>5}{data["mean_s"]:>9.3f}{data["max_s"]:>9.3f}  {outcomes}')

    faults = [row for row in events if row.get('kind') == 'step_failed']
    if faults or faults_only:
        lines.extend(['', 'Faults:' if faults else 'Faults: none'])
        lines.extend(format_row(row) for row in faults)
    if timeline:
        lines.extend(['', 'Timeline:'])
        lines.extend(format_row(row) for row in events if row.get('kind') in _TIMELINE_KINDS)
    return '\n'.join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', nargs='?', type=Path)
    parser.add_argument('--last', action='store_true', help='newest match in --root')
    parser.add_argument('--root', type=Path, default=Path('~/matches').expanduser())
    parser.add_argument('--timeline', action='store_true')
    parser.add_argument('--faults', action='store_true')
    args = parser.parse_args(argv)
    if args.last:
        matches = list_matches(args.root)
        if not matches:
            print(f'ERROR: no match in {args.root}')
            return 1
        folder = matches[-1]
    elif args.folder is not None:
        folder = args.folder.expanduser()
    else:
        parser.error('give a match folder or --last')
    if not folder.is_dir():
        print(f'ERROR: no such folder: {folder}')
        return 1
    print(format_report(folder, args.timeline, args.faults))
    return 0


if __name__ == '__main__':
    sys.exit(main())
