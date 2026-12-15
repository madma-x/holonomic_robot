"""Mock actuators with a manual clock, for tests without hardware. No ROS imports."""

from __future__ import annotations

from runtime_actuators.config import Actuator, Config, FEETECH, PUMP

_EPS = 1e-6


class DriverError(Exception):
    """A command was refused (outside limits, power cut, wrong use)."""


class MockClock:
    def __init__(self):
        self.now = 0.0


class MockServo:
    """Feetech-like servo: speed-limited, with position and current feedback.

    PWM servos report no position or current: they are "settled" once `travel_s`
    has passed, exactly like the real ones.
    """

    def __init__(self, actuator: Actuator, clock: MockClock, start_deg: float | None = None):
        self.actuator = actuator
        self.clock = clock
        self.has_feedback = actuator.driver == FEETECH
        start = actuator.min_deg if start_deg is None else start_deg
        self._pos = float(start)
        self.target_deg = float(start)
        self._speed = actuator.max_speed_deg_s
        self._done_at = clock.now
        self.powered = True
        self._contact: float | None = None
        self._contact_dir = 0.0
        self._contact_current_ma = 0.0

    @property
    def position_deg(self) -> float | None:
        return self._pos if self.has_feedback else None

    @property
    def current_ma(self) -> float | None:
        if not self.has_feedback:
            return None
        return self._contact_current_ma if self._pressing() else 0.0

    def set_contact(self, contact_deg: float, current_ma: float) -> None:
        """Place an object: moving toward it stops there and draws this current."""
        delta = contact_deg - self._pos
        self._contact = float(contact_deg)
        self._contact_dir = 1.0 if delta >= 0 else -1.0
        self._contact_current_ma = float(current_ma)

    def clear_contact(self) -> None:
        self._contact = None

    def _pressing(self) -> bool:
        return (self.powered and self._contact is not None
                and abs(self._pos - self._contact) < _EPS
                and (self.target_deg - self._contact) * self._contact_dir >= -_EPS)

    def command(self, target_deg: float, speed_deg_s: float | None = None) -> None:
        if not self.powered:
            raise DriverError(f'{self.actuator.name}: no power')
        if not self.actuator.min_deg <= target_deg <= self.actuator.max_deg:
            raise DriverError(f'{self.actuator.name}: {target_deg} deg is outside limits '
                              f'[{self.actuator.min_deg}, {self.actuator.max_deg}]')
        if speed_deg_s is not None and speed_deg_s <= 0:
            raise DriverError(f'{self.actuator.name}: speed must be positive')
        self.target_deg = float(target_deg)
        if self.has_feedback:
            limit = self.actuator.max_speed_deg_s
            self._speed = limit if speed_deg_s is None else min(speed_deg_s, limit)
        else:
            self._pos = float(target_deg)
            self._done_at = self.clock.now + self.actuator.travel_s

    def settled(self) -> bool:
        if not self.powered:
            return False
        if not self.has_feedback:
            return self.clock.now + _EPS >= self._done_at
        return abs(self._pos - self.target_deg) <= self.actuator.tolerance_deg

    def advance(self, dt: float) -> None:
        if not self.powered or not self.has_feedback:
            return
        remaining = self.target_deg - self._pos
        if abs(remaining) < _EPS:
            return
        direction = 1.0 if remaining > 0 else -1.0
        next_pos = self._pos + direction * min(self._speed * dt, abs(remaining))
        if self._contact is not None and direction == self._contact_dir \
                and (self._pos - self._contact) * direction <= _EPS \
                and (next_pos - self._contact) * direction > 0:
            next_pos = self._contact
        self._pos = next_pos

    def cut_power(self) -> None:
        self.powered = False

    def restore_power(self) -> None:
        """Power is back: stay where it is, nothing moves until commanded."""
        self.powered = True
        self.target_deg = self._pos
        self._done_at = self.clock.now


class MockPump:
    def __init__(self, actuator: Actuator):
        self.actuator = actuator
        self.enabled = False
        self.powered = True

    def set(self, enable: bool) -> None:
        if enable and not self.powered:
            raise DriverError(f'{self.actuator.name}: no power')
        self.enabled = bool(enable)

    def cut_power(self) -> None:
        self.powered = False
        self.enabled = False

    def restore_power(self) -> None:
        self.powered = True


class MockDrivers:
    """One mock per configured actuator, sharing a clock and a power line."""

    def __init__(self, config: Config, start_at_stow: bool = False):
        self.clock = MockClock()
        self.devices: dict[str, MockServo | MockPump] = {
            name: MockPump(actuator) if actuator.driver == PUMP
            else MockServo(actuator, self.clock,
                           actuator.poses.get('stow') if start_at_stow else None)
            for name, actuator in config.actuators.items()
        }

    def __getitem__(self, name: str):
        return self.devices[name]

    def advance(self, dt: float) -> None:
        self.clock.now += dt
        for device in self.devices.values():
            if isinstance(device, MockServo):
                device.advance(dt)

    def cut_power(self) -> None:
        for device in self.devices.values():
            device.cut_power()

    def restore_power(self) -> None:
        for device in self.devices.values():
            device.restore_power()
