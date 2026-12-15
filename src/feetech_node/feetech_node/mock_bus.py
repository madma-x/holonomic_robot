"""Register-level ST3215 simulation, for running feetech_node without hardware."""

from __future__ import annotations

import time
from typing import Callable, Optional

from feetech_node.st3215 import (
    CURRENT_MA_PER_LSB, DEFAULT_MIN_STARTING_FORCE, MAX_SPEED_STEPS, REG_GOAL_POSITION,
    REG_GOAL_SPEED, REG_MIN_STARTING_FORCE, REG_PRESENT_POSITION, REG_TORQUE_ENABLE,
    REG_TORQUE_LIMIT, deg_to_steps,
)

_IDLE_MA = 19.5
_MOVING_MA = 130.0


class _MockServo:
    def __init__(self, steps: int, now: float):
        self.position = float(steps)
        self.goal = int(steps)
        self.speed = 0
        self.torque = False
        self.torque_limit = 1000
        self.status = 0
        self.voltage = 74
        self.temperature = 30
        self.min_starting_force = DEFAULT_MIN_STARTING_FORCE
        self.contact: Optional[float] = None
        self.contact_dir = 1.0
        self.contact_ma = 0.0
        self.last_t = now

    def pressing(self) -> bool:
        return (self.torque and self.contact is not None
                and abs(self.position - self.contact) < 0.5
                and (self.goal - self.contact) * self.contact_dir >= -0.5)

    def update(self, now: float) -> None:
        dt, self.last_t = now - self.last_t, now
        remaining = self.goal - self.position
        if not self.torque or abs(remaining) < 1e-6 or dt <= 0:
            return
        direction = 1.0 if remaining > 0 else -1.0
        speed = self.speed or MAX_SPEED_STEPS
        next_position = self.position + direction * min(speed * dt, abs(remaining))
        if self.contact is not None and direction == self.contact_dir \
                and (self.position - self.contact) * direction <= 1e-6 \
                and (next_position - self.contact) * direction > 0:
            next_position = self.contact
        self.position = next_position

    def moving(self) -> bool:
        return self.torque and abs(self.goal - self.position) >= 1 and not self.pressing()

    def current_ma(self) -> float:
        if not self.torque:
            return 0.0
        if self.pressing():
            return self.contact_ma
        return _MOVING_MA if self.moving() else _IDLE_MA


class MockBus:
    """Implements the Bus protocol, and records every write for tests."""

    def __init__(self, start_steps: dict[int, int], clock: Callable[[], float] = time.monotonic):
        self.clock = clock
        self.servos = {sid: _MockServo(steps, clock()) for sid, steps in start_steps.items()}
        self.offline: set[int] = set()
        self.writes: list[tuple[int, int, int]] = []

    def set_contact(self, servo_id: int, contact_deg: float, current_ma: float) -> None:
        """Place an object: moving toward it stops there and draws this current."""
        servo = self.servos[servo_id]
        servo.update(self.clock())
        contact = float(deg_to_steps(contact_deg))
        servo.contact = contact
        servo.contact_dir = 1.0 if contact >= servo.position else -1.0
        servo.contact_ma = current_ma

    def _available(self, servo_id: int) -> bool:
        return servo_id in self.servos and servo_id not in self.offline

    def ping(self, servo_id):
        return self._available(servo_id)

    def read(self, servo_id, address, length):
        if not self._available(servo_id):
            return None
        servo = self.servos[servo_id]
        servo.update(self.clock())
        memory = bytearray(128)
        memory[REG_MIN_STARTING_FORCE:REG_MIN_STARTING_FORCE + 2] = \
            servo.min_starting_force.to_bytes(2, 'little')
        base = REG_PRESENT_POSITION
        memory[base:base + 2] = round(servo.position).to_bytes(2, 'little')
        memory[base + 6] = servo.voltage
        memory[base + 7] = servo.temperature
        memory[base + 9] = servo.status
        memory[base + 10] = int(servo.moving())
        lsb = round(servo.current_ma() / CURRENT_MA_PER_LSB)
        memory[base + 13:base + 15] = lsb.to_bytes(2, 'little')
        return bytes(memory[address:address + length])

    def write1(self, servo_id, address, value):
        if not self._available(servo_id):
            return False
        self.writes.append((servo_id, address, value))
        servo = self.servos[servo_id]
        servo.update(self.clock())
        if address == REG_TORQUE_ENABLE:
            servo.torque = bool(value)
        return True

    def write2(self, servo_id, address, value):
        if not self._available(servo_id):
            return False
        self.writes.append((servo_id, address, value))
        servo = self.servos[servo_id]
        servo.update(self.clock())
        if address == REG_GOAL_POSITION:
            servo.goal = value
        elif address == REG_GOAL_SPEED:
            servo.speed = value
        elif address == REG_TORQUE_LIMIT:
            servo.torque_limit = value
        return True

    def close(self):
        pass
