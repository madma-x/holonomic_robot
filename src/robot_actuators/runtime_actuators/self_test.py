"""Actuator self-test (the GUI's Check actuators button). No ROS.

One short job per actuator, one after the other, through the action engine:
  - Feetech: to stow, a small move (5 deg) inside the limits, back to stow. The
    job fails if the servo is offline, blocked or misses its setpoint. Position
    and current are read after it; temperature, voltage and error flags come from
    the caller's telemetry.
  - PWM: to stow. There is no feedback, so it only checks that the command went out.
  - Pump: on for 0.3 s, then off. No sensor either: checks the commands went out.
"""

from dataclasses import dataclass
import math
import time
from typing import Callable, Optional

from runtime_actuators.config import FEETECH, PUMP, PWM, Actuator, Config, Move, Pump, Wait

SMALL_MOVE_DEG = 5.0
PUMP_ON_S = 0.3
MAX_TEMPERATURE_C = 60.0
_VOLTAGE_FLAG = 0x01      # ST3215 bit 0: input voltage above the factory 8.0 V limit (2S full)


@dataclass
class ActuatorCheck:
    name: str
    driver: str
    ok: bool
    detail: str
    position_deg: float = math.nan
    current_ma: float = math.nan
    temperature_c: float = math.nan
    voltage_v: float = math.nan


def steps_for(actuator: Actuator) -> tuple:
    if actuator.driver == FEETECH:
        stow = actuator.poses['stow']
        probe = stow + SMALL_MOVE_DEG
        if probe > actuator.max_deg:
            probe = stow - SMALL_MOVE_DEG
        return (Move(actuator.name, 'stow', stow), Move(actuator.name, 'self_test', probe),
                Move(actuator.name, 'stow', stow))
    if actuator.driver == PWM:
        return (Move(actuator.name, 'stow', actuator.poses['stow']),)
    if actuator.driver == PUMP:
        return (Pump(actuator.name, True), Wait(PUMP_ON_S), Pump(actuator.name, False))
    raise ValueError(f'{actuator.name}: unknown driver {actuator.driver}')


def run_self_test(engine, config: Config, names: Optional[list] = None,
                  wait: Optional[Callable[[int], object]] = None,
                  telemetry: Optional[Callable[[Actuator], dict]] = None,
                  speed_scale: float = 0.3, settle_s: float = 0.0) -> list:
    """Check each actuator in turn and return one ActuatorCheck per actuator.

    `wait(job_id)` must return the JobResult once the job is done (the caller
    keeps the engine ticking). `telemetry(actuator)` may add temperature_c,
    voltage_v and error_flags for a Feetech servo. `settle_s`: wait before reading,
    so the reading is a sample taken after the last move (telemetry is periodic)."""
    selected = list(names) if names else list(config.actuators)
    checks = []
    for name in selected:
        actuator = config.actuators.get(name)
        if actuator is None:
            checks.append(ActuatorCheck(name, '?', False, 'unknown actuator'))
            continue
        submission = engine.submit_steps(f'self_test {name}', steps_for(actuator), speed_scale)
        if not submission.accepted:
            checks.append(ActuatorCheck(name, actuator.driver, False,
                                        f'not run: {submission.message}'))
            continue
        result = (wait or _poll(engine))(submission.job_id)
        check = ActuatorCheck(name, actuator.driver, bool(result.success),
                              'OK' if result.success else f'{result.reason}: {result.message}')
        if actuator.driver != FEETECH and result.success:
            check.detail = 'command sent (no feedback)'
        if actuator.driver == FEETECH:
            if settle_s > 0:
                time.sleep(settle_s)
            reading = engine.backend.read(actuator)
            if reading is not None:
                check.position_deg = _num(reading.position_deg)
                check.current_ma = _num(reading.current_ma)
            extra = telemetry(actuator) if telemetry else {}
            check.temperature_c = _num(extra.get('temperature_c'))
            check.voltage_v = _num(extra.get('voltage_v'))
            warnings = []
            if check.temperature_c >= MAX_TEMPERATURE_C:
                check.ok = False
                warnings.append(f'hot: {check.temperature_c:.0f} C')
            flags = int(extra.get('error_flags', 0) or 0) & ~_VOLTAGE_FLAG
            if flags:
                warnings.append(f'error flags 0x{flags:02x}')
            if warnings:
                check.detail += ' | ' + ', '.join(warnings)
        checks.append(check)
    return checks


def _num(value) -> float:
    return math.nan if value is None else float(value)


def _poll(engine, timeout_s: float = 10.0):
    def wait(job_id):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            result = engine.result(job_id)
            if result is not None:
                return result
            time.sleep(0.02)
        engine.cancel(job_id)
        time.sleep(0.2)
        return engine.result(job_id) or _Timeout(job_id)
    return wait


@dataclass
class _Timeout:
    job_id: int
    success: bool = False
    reason: str = 'timeout'
    message: str = 'self-test job did not finish'


def format_checks(checks: list) -> str:
    lines = []
    for c in checks:
        extra = []
        if not math.isnan(c.position_deg):
            extra.append(f'{c.position_deg:.1f} deg')
        if not math.isnan(c.current_ma):
            extra.append(f'{c.current_ma:.0f} mA')
        if not math.isnan(c.temperature_c):
            extra.append(f'{c.temperature_c:.0f} C')
        if not math.isnan(c.voltage_v):
            extra.append(f'{c.voltage_v:.1f} V')
        lines.append(f'{"OK  " if c.ok else "FAIL"} {c.name:22s} {c.detail}'
                     + (f'  [{", ".join(extra)}]' if extra else ''))
    return '\n'.join(lines)
