"""Test-match scenarios: load, check and resolve them (no ROS, unit-tested).

A scenario is a YAML list of steps run on the half table (or the sim):

    name: pick_side_P5
    team: yellow
    half_table: {wall_x: 1.56}      # false = full table
    match: true                     # start the match clock (recording, pump cut at the end)
    repeat: 1
    stop_on_fail: true
    steps:
      - pause: "put a stack on P5"
      - goto: {pick: P5, face: 1}           # NavigateToPose to the pre-pose, then straight in
      - action: {name: pick_side, args: {face: face1}, expect: succeeded}
      - drive: {forward: -0.15, face: 1}    # straight move, relative to a face
      - goto: {dock: Y1, face: 1}
      - action: {name: drop_side, args: {face: face1}}
      - wait: 0.5

goto targets: {pick: P<n>, face, approach?}, {dock: Y<n>|YC<n>, face}, {pose: [x, y, heading_deg], face},
{start: true}. `heading` is the direction the face points; the robot yaw is derived from it.
`pre_dist` (m, default 0.20): how far back the straight final approach starts; 0 = navigate
straight to the target; `stop_at_pre: true` (pick only) ends at the pre-pose. Every target and pre-pose footprint must lie on the table.
expect: an outcome (`succeeded`, `failed`, ...) or {outcome, reason}.
"""

from dataclasses import dataclass, field
import math
from typing import Optional

import yaml

from table_sim.field import Field
import numpy as np

from table_sim.geometry import (polygon_from_truncated_triangle, truncated_triangle_apothem,
                                truncated_triangle_circumradius)

FACE_ANGLES_DEG = (0.0, 120.0, 240.0)
FACE_LONG_M, FACE_SHORT_M = 0.22, 0.08
PRE_DIST_M = 0.20
PICK_STANDOFF_M = 0.012
STEP_KINDS = ('goto', 'drive', 'action', 'wait', 'pause')


class ScenarioError(ValueError):
    pass


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Target:
    """Where a goto ends: robot pose, and the pre-pose it drives straight in from."""
    label: str
    x: float
    y: float
    yaw: float
    pre_x: float
    pre_y: float
    navigate_only: bool = False     # stop at (x, y) after the Nav2 leg, no straight move


@dataclass
class Step:
    index: int
    kind: str
    label: str
    data: dict
    target: Optional[Target] = None


@dataclass
class Scenario:
    name: str
    team: str
    steps: list
    repeat: int = 1
    stop_on_fail: bool = True
    match: bool = True
    wall_x: Optional[float] = None
    source: dict = field(default_factory=dict)


def footprint(x: float, y: float, yaw: float, long_m: float = FACE_LONG_M,
              short_m: float = FACE_SHORT_M, face_angles_deg=FACE_ANGLES_DEG) -> np.ndarray:
    """Robot hexagon in the map frame (same shape as the sim and the strategy)."""
    local = polygon_from_truncated_triangle(long_m, short_m,
                                            [math.radians(a) for a in face_angles_deg])
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[x + c * px - s * py, y + s * px + c * py] for px, py in local])


def robot_yaw(face_heading: float, face: int) -> float:
    return wrap(face_heading - math.radians(FACE_ANGLES_DEG[face]))


def _target_from_heading(label, x, y, heading, face, pre_dist) -> Target:
    return Target(label, x, y, robot_yaw(heading, face),
                  x - pre_dist * math.cos(heading), y - pre_dist * math.sin(heading))


def resolve_goto(spec: dict, field_: Field, team: str) -> Target:
    face = int(spec.get('face', 0))
    if face not in (0, 1, 2):
        raise ScenarioError(f'face must be 0, 1 or 2, got {face}')
    pre_dist = float(spec.get('pre_dist', PRE_DIST_M))
    if pre_dist < 0:
        raise ScenarioError('pre_dist must be >= 0')
    r_in = truncated_triangle_apothem(FACE_LONG_M, FACE_SHORT_M)
    if 'pick' in spec:
        label = str(spec['pick'])
        name = field_.name_by_label().get(label)
        stack = next((s for s in field_.stacks if s.name == name), None)
        if stack is None:
            raise ScenarioError(f'unknown stack {label} (P1..P10)')
        spots = field_.pick_spots(stack, r_in, PICK_STANDOFF_M, pre_dist)
        if 'approach' in spec:
            wanted = {'-x': math.pi, '+x': 0.0, '-y': -math.pi / 2, '+y': math.pi / 2}.get(
                spec['approach'])
            if wanted is None:
                raise ScenarioError(f'approach must be -x, +x, -y or +y, got {spec["approach"]}')
            spots = [s for s in spots if abs(wrap(s.face_heading + math.pi - wanted)) < 0.1]
            if not spots:
                raise ScenarioError(f'{label} cannot be approached from {spec["approach"]}')
        spot = spots[0]
        if spec.get('stop_at_pre'):         # end at the approach point (to prepare the arms there)
            return Target(f'{label} face {face} approach', spot.pre_x, spot.pre_y,
                          robot_yaw(spot.face_heading, face), spot.pre_x, spot.pre_y, True)
        return Target(f'{label} face {face}', spot.x, spot.y, robot_yaw(spot.face_heading, face),
                      spot.pre_x, spot.pre_y)
    if 'dock' in spec:
        label = str(spec['dock'])
        if team != 'yellow':
            raise ScenarioError('dock poses exist for yellow only')
        zone = next((z for z in field_.team_zones(team) if z.label == label), None)
        if zone is None or zone.dock is None:
            raise ScenarioError(f'no dock pose for {label} (Y1..Y5, YC1..YC4)')
        x, y, heading = zone.dock
        return _target_from_heading(f'{label} face {face}', x, y, heading, face, pre_dist)
    if 'pose' in spec:
        try:
            x, y, heading_deg = (float(v) for v in spec['pose'])
        except (TypeError, ValueError):
            raise ScenarioError('pose must be [x, y, heading_deg]') from None
        return _target_from_heading(f'({x:.2f}, {y:.2f}) face {face}', x, y,
                                    math.radians(heading_deg), face, pre_dist)
    if spec.get('start'):
        x, y, yaw = field_.start_pose(team)
        return Target('start', x, y, yaw, x, y)
    raise ScenarioError(f'goto needs pick, dock, pose or start: {spec}')


def _check_on_table(target: Target, field_: Field) -> None:
    for name, (x, y) in (('target', (target.x, target.y)), ('pre-pose', (target.pre_x, target.pre_y))):
        out = off_table_m(x, y, target.yaw, field_)
        if out > 0:
            hint = ', use a smaller pre_dist' if name == 'pre-pose' else ''
            raise ScenarioError(f'{target.label}: the {name} footprint is {out * 1000:.0f} mm '
                                f'off the table{hint}')


def off_table_m(x: float, y: float, yaw: float, field_: Field) -> float:
    """How far the footprint at (x, y, yaw) sticks out of the table (<= 0: on the table)."""
    poly = footprint(x, y, yaw)
    return float(max(-poly[:, 0].min(), poly[:, 0].max() - field_.length,
                     -poly[:, 1].min(), poly[:, 1].max() - field_.width))


def _check_half_table(target: Target, wall_x: float) -> None:
    r = truncated_triangle_circumradius(FACE_LONG_M, FACE_SHORT_M)
    for name, x in (('target', target.x), ('pre-pose', target.pre_x)):
        if x + r > wall_x:
            raise ScenarioError(f'{target.label}: {name} at x = {x:.3f} reaches past the '
                                f'half-table wall (x = {wall_x:.2f})')


def _parse_expect(value) -> tuple:
    if value is None:
        return 'succeeded', None
    if isinstance(value, str):
        return value, None
    if isinstance(value, dict) and 'outcome' in value:
        return str(value['outcome']), (None if value.get('reason') is None else str(value['reason']))
    raise ScenarioError(f'expect must be an outcome or {{outcome, reason}}: {value}')


def parse_step(index: int, raw, field_: Field, team: str, wall_x: Optional[float]) -> Step:
    if not isinstance(raw, dict) or len(raw) != 1:
        raise ScenarioError(f'step {index}: one of {", ".join(STEP_KINDS)} per step, got {raw}')
    kind, data = next(iter(raw.items()))
    if kind not in STEP_KINDS:
        raise ScenarioError(f'step {index}: unknown step `{kind}`')
    if kind == 'goto':
        if not isinstance(data, dict):
            raise ScenarioError(f'step {index}: goto needs a mapping')
        target = resolve_goto(data, field_, team)
        _check_on_table(target, field_)
        if wall_x is not None:
            _check_half_table(target, wall_x)
        return Step(index, kind, f'goto {target.label}', dict(data), target)
    if kind == 'drive':
        if not isinstance(data, dict) or not ({'forward', 'lateral'} & set(data)):
            raise ScenarioError(f'step {index}: drive needs forward and/or lateral (m)')
        face = int(data.get('face', 0))
        if face not in (0, 1, 2):
            raise ScenarioError(f'step {index}: face must be 0, 1 or 2')
        fwd, lat = float(data.get('forward', 0.0)), float(data.get('lateral', 0.0))
        return Step(index, kind, f'drive face {face} fwd {fwd:+.2f} lat {lat:+.2f}',
                    {'forward': fwd, 'lateral': lat, 'face': face})
    if kind == 'action':
        if isinstance(data, str):
            data = {'name': data}
        if not isinstance(data, dict) or 'name' not in data:
            raise ScenarioError(f'step {index}: action needs a name')
        outcome, reason = _parse_expect(data.get('expect'))
        args = {str(k): str(v) for k, v in (data.get('args') or {}).items()}
        policy = str(data.get('policy', 'reject')).lower()
        if policy not in ('reject', 'queue', 'preempt'):
            raise ScenarioError(f'step {index}: policy must be reject, queue or preempt')
        arg_text = ' '.join(f'{k}:={v}' for k, v in args.items())
        return Step(index, kind, f'{data["name"]} {arg_text}'.strip(),
                    {'name': str(data['name']), 'args': args, 'outcome': outcome, 'reason': reason,
                     'policy': policy, 'speed_scale': float(data.get('speed_scale', 1.0)),
                     'timeout_s': float(data.get('timeout_s', 20.0))})
    if kind == 'wait':
        return Step(index, kind, f'wait {float(data):.2f} s', {'seconds': float(data)})
    return Step(index, kind, f'pause: {data}', {'message': str(data)})


def load_scenario(path_or_data, field_: Field) -> Scenario:
    if isinstance(path_or_data, dict):
        raw = path_or_data
    else:
        with open(path_or_data) as f:
            raw = yaml.safe_load(f) or {}
    if not isinstance(raw, dict) or 'steps' not in raw:
        raise ScenarioError('a scenario needs `steps`')
    team = str(raw.get('team', 'yellow'))
    if team not in ('yellow', 'blue'):
        raise ScenarioError(f'team must be yellow or blue, got {team}')
    half = raw.get('half_table', {'wall_x': 1.56})
    wall_x = None
    if half not in (False, None):
        wall_x = float((half or {}).get('wall_x', 1.56)) if isinstance(half, dict) else 1.56
    steps = [parse_step(i + 1, s, field_, team, wall_x) for i, s in enumerate(raw['steps'] or [])]
    if not steps:
        raise ScenarioError('a scenario needs at least one step')
    return Scenario(name=str(raw.get('name', 'scenario')), team=team, steps=steps,
                    repeat=max(1, int(raw.get('repeat', 1))),
                    stop_on_fail=bool(raw.get('stop_on_fail', True)),
                    match=bool(raw.get('match', True)), wall_x=wall_x, source=raw)


def drive_target(pose: tuple, forward: float, lateral: float, face: int) -> tuple:
    """Pose after a straight move of (forward, lateral) in a face's frame, yaw kept."""
    x, y, yaw = pose
    heading = yaw + math.radians(FACE_ANGLES_DEG[face])
    return (x + forward * math.cos(heading) - lateral * math.sin(heading),
            y + forward * math.sin(heading) + lateral * math.cos(heading), yaw)


def expect_ok(step: Step, outcome: str, reason: str) -> bool:
    if outcome != step.data['outcome']:
        return False
    return step.data['reason'] is None or reason == step.data['reason']


def summarize(runs: list) -> list:
    """Per step over all runs: label, passed, ran, mean/min/max duration of the passed ones."""
    rows = {}
    for run in runs:
        for r in run:
            row = rows.setdefault(r['index'], {'index': r['index'], 'label': r['label'],
                                               'passed': 0, 'ran': 0, 'durations': []})
            row['ran'] += 1
            if r['ok']:
                row['passed'] += 1
                row['durations'].append(r['duration_s'])
    out = []
    for index in sorted(rows):
        row = rows.pop(index)
        d = row.pop('durations')
        row.update(mean_s=round(sum(d) / len(d), 3) if d else None,
                   min_s=round(min(d), 3) if d else None, max_s=round(max(d), 3) if d else None)
        out.append(row)
    return out
