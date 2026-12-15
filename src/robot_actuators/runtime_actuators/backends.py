"""Engine backend on the Phase 1 mock drivers. No ROS imports."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from runtime_actuators.config import Actuator, Config
from runtime_actuators.engine import (
    OpResult, REASON_BLOCKED, REASON_HARDWARE, Reading,
)
from runtime_actuators.mock_drivers import DriverError, MockDrivers, MockPump, MockServo

_SAMPLE_HZ = 50


@dataclass
class _MockOp:
    actuator: Actuator
    target_deg: float
    deadline: float
    failure: Optional[OpResult] = None


class MockBackend:
    def __init__(self, config: Config, drivers: MockDrivers):
        self.config = config
        self.drivers = drivers
        self._samples: dict[str, Reading] = {}

    def begin_move(self, actuator, target_deg, speed_scale, now):
        device = self.drivers[actuator.name]
        try:
            if device.has_feedback:
                speed = actuator.max_speed_deg_s * speed_scale
                travel = abs(target_deg - device.position_deg) / speed
                device.command(target_deg, speed)
                deadline = now + travel + actuator.timeout_s
            else:
                device.command(target_deg)
                deadline = now + actuator.travel_s + 0.1
        except DriverError as exc:
            return _MockOp(actuator, target_deg, now, OpResult(False, REASON_HARDWARE, str(exc)))
        return _MockOp(actuator, target_deg, deadline)

    def poll_move(self, op, now):
        if op.failure is not None:
            return op.failure
        device = self.drivers[op.actuator.name]
        if not device.powered:
            return OpResult(False, REASON_HARDWARE, f'{op.actuator.name}: no power')
        reached = device.position_deg if device.has_feedback else op.target_deg
        if device.settled():
            return OpResult(True, reached_deg=reached)
        if now >= op.deadline:
            self._hold(device)
            return OpResult(False, REASON_BLOCKED,
                            f'{op.actuator.name}: blocked at {reached:.1f} deg', reached)
        return None

    def cancel_move(self, op):
        if op.failure is None:
            self._hold(self.drivers[op.actuator.name])

    @staticmethod
    def _hold(device: MockServo) -> None:
        if device.powered and device.has_feedback:
            device.command(device.position_deg)

    def set_pump(self, actuator, enable):
        try:
            self.drivers[actuator.name].set(enable)
        except DriverError as exc:
            return False, str(exc)
        return True, 'OK'

    def read(self, actuator):
        device = self.drivers[actuator.name]
        if isinstance(device, MockPump) or not device.powered:
            return None
        # Like real telemetry: one value per sample period, not a live value.
        seq = int(self.drivers.clock.now * _SAMPLE_HZ + 1e-6)
        sample = self._samples.get(actuator.name)
        if sample is None or sample.seq != seq:
            sample = Reading(device.position_deg, device.current_ma, seq)
            self._samples[actuator.name] = sample
        return sample

    def not_ready(self):
        return [name for name, device in self.drivers.devices.items() if not device.powered]
