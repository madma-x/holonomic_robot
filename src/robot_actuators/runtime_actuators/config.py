"""Load and validate actuators.yaml and actions.yaml. No ROS imports.

All problems are collected and reported together, each with its YAML path, so
one run of `actuator_check` shows everything to fix before anything moves.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import itertools
from pathlib import Path
import re
from typing import Any, Union

import yaml

FEETECH, PWM, PUMP = 'feetech', 'pwm', 'pump'
_NAME_RE = re.compile(r'^[a-z0-9_]+\.[a-z0-9_]+$')
_ARG_RE = re.compile(r'\{([a-zA-Z_][a-zA-Z0-9_]*)\}')
_ID_RANGE = {FEETECH: (0, 253), PWM: (0, 15), PUMP: (0, 255)}
_DEG_RANGE = {FEETECH: (0.0, 360.0), PWM: (0.0, 180.0)}
FEETECH_MAX_SPEED_DEG_S = 3400 * 360.0 / 4096    # ST3215 maximum: 3400 steps/s


class ConfigError(Exception):
    """The configuration is invalid; `issues` lists every problem found."""

    def __init__(self, issues: list[str]):
        self.issues = list(issues)
        super().__init__('\n'.join(self.issues))


class _StrictLoader(yaml.SafeLoader):
    """SafeLoader that refuses duplicate keys (PyYAML keeps the last silently)."""


def _construct_mapping(loader, node):
    seen = set()
    for key_node, _ in node.value:
        key = loader.construct_object(key_node, deep=True)
        if key in seen:
            raise yaml.constructor.ConstructorError(
                None, None, f'duplicate key {key!r}', key_node.start_mark)
        seen.add(key)
    return yaml.SafeLoader.construct_mapping(loader, node, deep=True)


_StrictLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_mapping)


@dataclass(frozen=True)
class Actuator:
    name: str
    driver: str
    id: int
    poses: dict[str, float] = field(default_factory=dict)
    min_deg: float = 0.0
    max_deg: float = 0.0
    max_speed_deg_s: float = 0.0
    torque_pct: float = 0.0
    tolerance_deg: float = 0.0
    timeout_s: float = 0.0
    travel_s: float = 0.0
    min_grip_current_ma: float | None = None
    settle_on_s: float = 0.0
    settle_off_s: float = 0.0


@dataclass(frozen=True)
class Move:
    actuator: str
    pose: str
    target_deg: float


@dataclass(frozen=True)
class Pump:
    actuator: str
    enable: bool


@dataclass(frozen=True)
class Wait:
    seconds: float


@dataclass(frozen=True)
class Parallel:
    branches: tuple[tuple['Step', ...], ...]


@dataclass(frozen=True)
class Emit:
    name: str


@dataclass(frozen=True)
class WaitEvent:
    name: str
    timeout_s: float


@dataclass(frozen=True)
class Check:
    actuators: tuple[str, ...]
    at_setpoint: bool
    min_current: bool
    hold_s: float


Step = Union[Move, Pump, Wait, Parallel, Emit, WaitEvent, Check]


@dataclass(frozen=True)
class ActionDef:
    name: str
    args: dict[str, tuple[str, ...]]
    steps: tuple[Any, ...]
    on_fail: str
    description: str = ''
    best_effort: bool = False

    def combinations(self) -> list[dict[str, str]]:
        names = list(self.args)
        return [dict(zip(names, values))
                for values in itertools.product(*(self.args[n] for n in names))]


def _is_num(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _check_keys(raw: Any, required: set, optional: set, path: str, issues: list) -> bool:
    if not isinstance(raw, dict):
        issues.append(f'{path}: expected a mapping')
        return False
    ok = True
    for key in sorted(required - set(raw), key=str):
        issues.append(f'{path}: missing `{key}`')
        ok = False
    for key in sorted(set(raw) - required - optional, key=str):
        hint = ' (YAML reads `on`/`off` as booleans, use `enable`)' if isinstance(key, bool) else ''
        issues.append(f'{path}: unknown key `{key}`{hint}')
        ok = False
    return ok


def _positive(raw: dict, key: str, path: str, issues: list, zero_ok: bool = False) -> float:
    value = raw.get(key)
    if not _is_num(value) or value < 0 or (value == 0 and not zero_ok):
        issues.append(f'{path}.{key}: must be a {"non-negative" if zero_ok else "positive"} number')
        return 0.0
    return float(value)


def _parse_servo(name, raw, driver, path, issues) -> Actuator | None:
    required = {'driver', 'id', 'limits', 'poses'}
    if driver == FEETECH:
        required |= {'tolerance_deg', 'timeout_s'}
        optional = {'min_grip_current_ma'}
        limit_keys = {'min_deg', 'max_deg', 'max_speed_deg_s', 'torque_pct'}
    else:
        required |= {'travel_s'}
        optional = set()
        limit_keys = {'min_deg', 'max_deg'}
    if not _check_keys(raw, required, optional, path, issues):
        return None
    limits = raw['limits']
    if not _check_keys(limits, limit_keys, set(), f'{path}.limits', issues):
        return None

    low, high = _DEG_RANGE[driver]
    min_deg, max_deg = limits['min_deg'], limits['max_deg']
    if not _is_num(min_deg) or not _is_num(max_deg) or not low <= min_deg < max_deg <= high:
        issues.append(f'{path}.limits: need {low:g} <= min_deg < max_deg <= {high:g}')
        return None

    extra: dict[str, Any] = {}
    if driver == FEETECH:
        extra['max_speed_deg_s'] = _positive(limits, 'max_speed_deg_s', f'{path}.limits', issues)
        if extra['max_speed_deg_s'] > FEETECH_MAX_SPEED_DEG_S:
            issues.append(f'{path}.limits.max_speed_deg_s: ST3215 maximum is '
                          f'{FEETECH_MAX_SPEED_DEG_S:.1f} deg/s')
        torque = limits['torque_pct']
        if not _is_num(torque) or not 0 < torque <= 100:
            issues.append(f'{path}.limits.torque_pct: must be in (0, 100]')
            torque = 0.0
        extra['torque_pct'] = float(torque)
        extra['tolerance_deg'] = _positive(raw, 'tolerance_deg', path, issues)
        extra['timeout_s'] = _positive(raw, 'timeout_s', path, issues)
        if 'min_grip_current_ma' in raw:
            extra['min_grip_current_ma'] = _positive(raw, 'min_grip_current_ma', path, issues)
    else:
        extra['travel_s'] = _positive(raw, 'travel_s', path, issues)

    poses = raw['poses']
    if not isinstance(poses, dict) or not poses:
        issues.append(f'{path}.poses: need at least one pose')
        return None
    clean: dict[str, float] = {}
    for pose, deg in poses.items():
        if not isinstance(pose, str) or not _is_num(deg):
            issues.append(f'{path}.poses.{pose}: need a name and a number')
        elif not min_deg <= deg <= max_deg:
            issues.append(f'{path}.poses.{pose}: {deg} is outside limits [{min_deg}, {max_deg}]')
        else:
            clean[pose] = float(deg)
    if 'stow' not in poses:
        issues.append(f'{path}.poses: missing `stow`, reset needs it')
    tolerance = extra.get('tolerance_deg', 0.0)
    for (pose_a, deg_a), (pose_b, deg_b) in itertools.combinations(clean.items(), 2):
        # identical values are a deliberate alias (e.g. stow = horizontal)
        if driver == FEETECH and 0 < abs(deg_a - deg_b) <= tolerance:
            issues.append(f'{path}.poses: `{pose_a}` and `{pose_b}` are within the '
                          f'{tolerance:g} deg tolerance, a move between them would finish at once')
    return Actuator(name=name, driver=driver, id=raw['id'], poses=clean,
                    min_deg=float(min_deg), max_deg=float(max_deg), **extra)


def _parse_actuators(data: Any, issues: list) -> dict[str, Actuator]:
    if not _check_keys(data, {'actuators'}, set(), 'actuators.yaml', issues):
        return {}
    raw_all = data['actuators']
    if not isinstance(raw_all, dict) or not raw_all:
        issues.append('actuators: need at least one actuator')
        return {}

    result: dict[str, Actuator] = {}
    used_ids: dict[tuple[str, int], str] = {}
    for name, raw in raw_all.items():
        path = f'actuators.{name}'
        if not isinstance(name, str) or not _NAME_RE.match(name):
            issues.append(f'{path}: name must look like `face0.elevator`')
            continue
        if not isinstance(raw, dict):
            issues.append(f'{path}: expected a mapping')
            continue
        driver = raw.get('driver')
        if driver not in _ID_RANGE:
            issues.append(f'{path}.driver: must be one of {sorted(_ID_RANGE)}')
            continue
        if driver == PUMP:
            if not _check_keys(raw, {'driver', 'id', 'settle_on_s', 'settle_off_s'}, set(), path, issues):
                continue
            actuator = Actuator(name=name, driver=PUMP, id=raw['id'],
                                settle_on_s=_positive(raw, 'settle_on_s', path, issues, zero_ok=True),
                                settle_off_s=_positive(raw, 'settle_off_s', path, issues, zero_ok=True))
        else:
            actuator = _parse_servo(name, raw, driver, path, issues)
            if actuator is None:
                continue
        low, high = _ID_RANGE[driver]
        if not isinstance(actuator.id, int) or isinstance(actuator.id, bool) \
                or not low <= actuator.id <= high:
            issues.append(f'{path}.id: must be an integer in [{low}, {high}]')
        else:
            other = used_ids.setdefault((driver, actuator.id), name)
            if other != name:
                issues.append(f'{path}.id: {driver} ID {actuator.id} is already used by {other}')
        result[name] = actuator
    return result


def _parse_actions(data: Any, issues: list) -> dict[str, ActionDef]:
    if not _check_keys(data, {'actions'}, set(), 'actions.yaml', issues):
        return {}
    raw_all = data['actions']
    if not isinstance(raw_all, dict) or not raw_all:
        issues.append('actions: need at least one action')
        return {}

    result: dict[str, ActionDef] = {}
    for name, raw in raw_all.items():
        path = f'actions.{name}'
        if not _check_keys(raw, {'steps', 'on_fail'}, {'args', 'description', 'best_effort'},
                           path, issues):
            continue
        if not isinstance(raw.get('best_effort', False), bool):
            issues.append(f'{path}.best_effort: must be true or false')
            continue
        if not isinstance(raw['steps'], list) or not raw['steps']:
            issues.append(f'{path}.steps: need at least one step')
            continue
        if not isinstance(raw['on_fail'], str):
            issues.append(f'{path}.on_fail: must be an action name or `none`')
            continue
        args: dict[str, tuple[str, ...]] = {}
        raw_args = raw.get('args', {})
        if not isinstance(raw_args, dict):
            issues.append(f'{path}.args: expected {{arg: [allowed values]}}')
            continue
        for arg, values in raw_args.items():
            if not isinstance(values, list) or not values:
                issues.append(f'{path}.args.{arg}: need a list of allowed values')
            else:
                args[str(arg)] = tuple(str(v) for v in values)
        result[name] = ActionDef(name=name, args=args, steps=tuple(raw['steps']),
                                 on_fail=raw['on_fail'], description=str(raw.get('description', '')),
                                 best_effort=raw.get('best_effort', False))
    return result


def resources(steps) -> frozenset[str]:
    """Every actuator used by these steps, so overlapping jobs can be detected."""
    found: set[str] = set()
    for step in steps:
        if isinstance(step, (Move, Pump)):
            found.add(step.actuator)
        elif isinstance(step, Check):
            found.update(step.actuators)
        elif isinstance(step, Parallel):
            for branch in step.branches:
                found |= resources(branch)
    return frozenset(found)


def _walk(steps):
    for step in steps:
        yield step
        if isinstance(step, Parallel):
            for branch in step.branches:
                yield from _walk(branch)


class _Expander:
    """Turns raw YAML steps into typed steps, inlining `call` and arguments."""

    def __init__(self, config: 'Config'):
        self.config = config
        self.issues: list[str] = []

    def action(self, name: str, args: dict, path: str, stack: tuple = ()) -> list:
        action = self.config.actions.get(name)
        if action is None:
            self.issues.append(f'{path}: unknown action `{name}`')
            return []
        if name in stack:
            self.issues.append(f'{path}: call cycle {" -> ".join(stack + (name,))}')
            return []
        if set(args) != set(action.args):
            self.issues.append(f'{path}: `{name}` needs args {sorted(action.args)}, got {sorted(args)}')
            return []
        for arg, value in args.items():
            if str(value) not in action.args[arg]:
                self.issues.append(f'{path}: `{name}` arg {arg}={value} not in {list(action.args[arg])}')
                return []
        clean = {k: str(v) for k, v in args.items()}
        out: list = []
        for i, raw in enumerate(action.steps):
            out += self.step(raw, clean, f'{path}.steps[{i}]', stack + (name,))
        return out

    def _fill(self, text: Any, args: dict, path: str) -> str:
        if not isinstance(text, str):
            self.issues.append(f'{path}: expected text, got {text!r}')
            return ''

        def replace(match):
            if match.group(1) not in args:
                self.issues.append(f'{path}: unknown argument {{{match.group(1)}}}')
                return match.group(0)
            return args[match.group(1)]
        return _ARG_RE.sub(replace, text)

    def _actuator(self, raw: Any, args: dict, path: str) -> Actuator | None:
        name = self._fill(raw, args, path)
        actuator = self.config.actuators.get(name)
        if actuator is None and name:
            self.issues.append(f'{path}: unknown actuator `{name}`')
        return actuator

    def step(self, raw: Any, args: dict, path: str, stack: tuple) -> list:
        if not isinstance(raw, dict) or len(raw) != 1:
            self.issues.append(f'{path}: a step must have exactly one type')
            return []
        kind, value = next(iter(raw.items()))
        handler = {'move': self._move, 'pump': self._pump, 'wait': self._wait,
                   'parallel': self._parallel, 'call': self._call, 'event': self._event,
                   'wait_event': self._wait_event, 'check': self._check}.get(kind)
        if handler is None:
            self.issues.append(f'{path}: unknown step type `{kind}`')
            return []
        return handler(value, args, f'{path}.{kind}', stack)

    def _move(self, value, args, path, _stack):
        if not _check_keys(value, {'actuator', 'pose'}, set(), path, self.issues):
            return []
        actuator = self._actuator(value['actuator'], args, path)
        if actuator is None:
            return []
        if actuator.driver == PUMP:
            self.issues.append(f'{path}: `{actuator.name}` is a pump, use a `pump` step')
            return []
        pose = self._fill(value['pose'], args, path)
        if pose not in actuator.poses:
            self.issues.append(f'{path}: `{actuator.name}` has no pose `{pose}` '
                               f'(has {sorted(actuator.poses)})')
            return []
        return [Move(actuator.name, pose, actuator.poses[pose])]

    def _pump(self, value, args, path, _stack):
        if not _check_keys(value, {'actuator', 'enable'}, set(), path, self.issues):
            return []
        actuator = self._actuator(value['actuator'], args, path)
        if actuator is None:
            return []
        if actuator.driver != PUMP:
            self.issues.append(f'{path}: `{actuator.name}` is not a pump')
            return []
        if not isinstance(value['enable'], bool):
            self.issues.append(f'{path}.enable: must be true or false')
            return []
        return [Pump(actuator.name, value['enable'])]

    def _wait(self, value, _args, path, _stack):
        if not _is_num(value) or value <= 0:
            self.issues.append(f'{path}: must be a positive number of seconds')
            return []
        return [Wait(float(value))]

    def _parallel(self, value, args, path, stack):
        if not isinstance(value, list) or len(value) < 2:
            self.issues.append(f'{path}: need at least two steps')
            return []
        branches = []
        owner: dict[str, int] = {}
        for i, child in enumerate(value):
            branch = tuple(self.step(child, args, f'{path}[{i}]', stack))
            branches.append(branch)
            for name in sorted(resources(branch)):
                if name in owner:
                    self.issues.append(f'{path}: `{name}` is used by parallel branches '
                                       f'{owner[name]} and {i}')
                owner.setdefault(name, i)
        return [Parallel(tuple(branches))]

    def _call(self, value, args, path, stack):
        if isinstance(value, str):
            target, call_args = value, {}
        else:
            if not _check_keys(value, {'action'}, {'args'}, path, self.issues):
                return []
            target, call_args = value['action'], value.get('args', {})
            if not isinstance(call_args, dict):
                self.issues.append(f'{path}.args: expected a mapping')
                return []
        filled = {str(k): self._fill(str(v), args, f'{path}.args.{k}') for k, v in call_args.items()}
        return self.action(target, filled, path, stack)

    def _event(self, value, args, path, _stack):
        name = self._fill(value, args, path)
        return [Emit(name)] if name else []

    def _wait_event(self, value, args, path, _stack):
        if not _check_keys(value, {'name', 'timeout_s'}, set(), path, self.issues):
            return []
        timeout = _positive(value, 'timeout_s', path, self.issues)
        name = self._fill(value['name'], args, path)
        return [WaitEvent(name, timeout)] if name and timeout else []

    def _check(self, value, args, path, _stack):
        if not _check_keys(value, {'actuators', 'at_setpoint', 'min_current'}, {'hold_s'},
                           path, self.issues):
            return []
        at_setpoint, min_current = value['at_setpoint'], value['min_current']
        if not isinstance(at_setpoint, bool) or not isinstance(min_current, bool) \
                or not (at_setpoint or min_current):
            self.issues.append(f'{path}: at_setpoint/min_current must be booleans, at least one true')
            return []
        if not isinstance(value['actuators'], list) or not value['actuators']:
            self.issues.append(f'{path}.actuators: need a list of actuators')
            return []
        hold = _positive(value, 'hold_s', path, self.issues, zero_ok=True) if 'hold_s' in value else 0.0
        names = []
        for raw_name in value['actuators']:
            actuator = self._actuator(raw_name, args, path)
            if actuator is None:
                continue
            if actuator.driver != FEETECH:
                self.issues.append(f'{path}: `{actuator.name}` has no feedback to check')
            elif min_current and actuator.min_grip_current_ma is None:
                self.issues.append(f'{path}: `{actuator.name}` has no min_grip_current_ma')
            else:
                names.append(actuator.name)
        return [Check(tuple(names), at_setpoint, min_current, hold)]


class Config:
    """A validated set of actuators and actions."""

    def __init__(self, actuators: dict[str, Actuator], actions: dict[str, ActionDef]):
        self.actuators = actuators
        self.actions = actions

    @classmethod
    def from_data(cls, actuators_data: Any, actions_data: Any) -> 'Config':
        issues: list[str] = []
        config = cls(_parse_actuators(actuators_data, issues), _parse_actions(actions_data, issues))
        issues += config._validate_actions()
        if issues:
            raise ConfigError(list(dict.fromkeys(issues)))
        return config

    @classmethod
    def load(cls, actuators_path: str | Path, actions_path: str | Path) -> 'Config':
        data = []
        for path in (actuators_path, actions_path):
            try:
                with open(path, encoding='utf-8') as handle:
                    data.append(yaml.load(handle, Loader=_StrictLoader))
            except (OSError, yaml.YAMLError) as exc:
                raise ConfigError([f'{path}: {exc}']) from exc
        return cls.from_data(data[0], data[1])

    def expand(self, name: str, **args) -> tuple:
        """The typed steps of one action, with arguments and calls resolved."""
        expander = _Expander(self)
        steps = expander.action(name, args, f'actions.{name}')
        if expander.issues:
            raise ConfigError(expander.issues)
        return tuple(steps)

    def _validate_actions(self) -> list[str]:
        expander = _Expander(self)
        emitted: set[str] = set()
        waits: list[tuple[str, str]] = []
        for name, action in self.actions.items():
            path = f'actions.{name}'
            for combo in action.combinations():
                steps = expander.action(name, combo, path)
                for step in _walk(steps):
                    if isinstance(step, Emit):
                        emitted.add(step.name)
                    elif isinstance(step, WaitEvent):
                        waits.append((path, step.name))
                if action.on_fail != 'none':
                    self._validate_cleanup(action, combo, expander, f'{path}.on_fail', steps)
        for path, event in waits:
            if event not in emitted:
                expander.issues.append(f'{path}: waits for `{event}`, which no action emits')
        return expander.issues

    def _validate_cleanup(self, action, combo, expander, path, steps) -> None:
        target = self.actions.get(action.on_fail)
        if target is None:
            expander.issues.append(f'{path}: unknown action `{action.on_fail}`')
            return
        if target.on_fail != 'none':
            expander.issues.append(f'{path}: cleanup `{target.name}` must itself have on_fail: none')
        missing = set(target.args) - set(combo)
        if missing:
            expander.issues.append(f'{path}: cleanup `{target.name}` needs args {sorted(missing)}')
            return
        cleanup = expander.action(target.name, {k: combo[k] for k in target.args}, path)
        extra = resources(cleanup) - resources(steps)
        if extra:   # a cleanup must always be able to run with the locks its job holds
            expander.issues.append(f'{path}: cleanup `{target.name}` uses actuators '
                                   f'the action does not: {sorted(extra)}')
