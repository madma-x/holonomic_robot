"""ST3215 register map, unit conversions and servo control. No ROS imports.

Register data: "ST3215 Memory Table Parsing V3.7" (Feetech / Waveshare).
This driver only writes SRAM registers (address >= 40): nothing it does can
change the servo's EEPROM configuration.
"""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import Callable, Iterable, Optional, Protocol, TYPE_CHECKING

if TYPE_CHECKING:
    from runtime_actuators.config import Actuator

# EEPROM (read only for this driver)
REG_MIN_STARTING_FORCE = 24
# SRAM
FIRST_SRAM_REGISTER = 40
REG_TORQUE_ENABLE = 40
REG_GOAL_POSITION = 42
REG_GOAL_SPEED = 46
REG_TORQUE_LIMIT = 48
REG_PRESENT_POSITION = 56
REG_PRESENT_CURRENT = 69
TELEMETRY_LENGTH = REG_PRESENT_CURRENT + 2 - REG_PRESENT_POSITION   # 56..70, one bus read

STEPS_PER_TURN = 4096
MAX_STEP = 4095
DEG_PER_STEP = 360.0 / STEPS_PER_TURN
MAX_SPEED_STEPS = 3400
CURRENT_MA_PER_LSB = 6.5
MAX_CURRENT_LSB = 511
DEFAULT_MIN_STARTING_FORCE = 16

ERR_VOLTAGE = 1 << 0
ERR_SENSOR = 1 << 1
ERR_TEMPERATURE = 1 << 2
ERR_CURRENT = 1 << 3
ERR_ANGLE = 1 << 4
ERR_OVERLOAD = 1 << 5
# Voltage is only a warning: the factory limit is 8.0 V and a full 2S battery is
# 8.4 V, and the servo's default unloading conditions do not include voltage.
FATAL_ERRORS = ERR_SENSOR | ERR_TEMPERATURE | ERR_CURRENT | ERR_ANGLE | ERR_OVERLOAD
_ERROR_NAMES = ((ERR_VOLTAGE, 'voltage'), (ERR_SENSOR, 'sensor'), (ERR_TEMPERATURE, 'temperature'),
                (ERR_CURRENT, 'current'), (ERR_ANGLE, 'angle'), (ERR_OVERLOAD, 'overload'))


def deg_to_steps(deg: float) -> int:
    return max(0, min(MAX_STEP, round(deg / DEG_PER_STEP)))


def steps_to_deg(steps: int) -> float:
    return steps * DEG_PER_STEP


def speed_to_steps(speed_deg_s: float) -> int:
    """Goal speed register (steps/s). Never 0, which would mean maximum speed."""
    return max(1, min(MAX_SPEED_STEPS, round(abs(speed_deg_s) / DEG_PER_STEP)))


def torque_pct_to_register(torque_pct: float) -> int:
    return max(0, min(1000, round(torque_pct * 10.0)))


def decode_sign_magnitude(raw: int, sign_bit: int = 15) -> int:
    return -(raw & ~(1 << sign_bit)) if raw & (1 << sign_bit) else raw


def decode_current_ma(raw: int) -> float:
    """Current magnitude in mA.

    The table gives 6.5 mA/LSB and a 500 LSB range but not the sign encoding,
    so both sign-magnitude and two's complement are accepted.
    """
    magnitude = raw & 0x7FFF
    if magnitude > MAX_CURRENT_LSB:
        magnitude = 0x10000 - raw
    return magnitude * CURRENT_MA_PER_LSB


def error_names(flags: int) -> str:
    return ', '.join(name for bit, name in _ERROR_NAMES if flags & bit) or 'none'


@dataclass(frozen=True)
class Telemetry:
    position_steps: int
    position_deg: float
    speed_deg_s: float
    voltage_v: float
    temperature_c: int
    status: int
    moving: bool
    current_ma: float


def parse_telemetry(data: bytes) -> Telemetry:
    """Decode the block read of registers 56..70."""
    position = decode_sign_magnitude(data[0] | data[1] << 8)
    speed = decode_sign_magnitude(data[2] | data[3] << 8)
    return Telemetry(
        position_steps=position,
        position_deg=steps_to_deg(position),
        speed_deg_s=steps_to_deg(speed),
        voltage_v=data[6] / 10.0,
        temperature_c=data[7],
        status=data[9],
        moving=bool(data[10]),
        current_ma=decode_current_ma(data[13] | data[14] << 8),
    )


class Bus(Protocol):
    def ping(self, servo_id: int) -> bool: ...
    def read(self, servo_id: int, address: int, length: int) -> Optional[bytes]: ...
    def write1(self, servo_id: int, address: int, value: int) -> bool: ...
    def write2(self, servo_id: int, address: int, value: int) -> bool: ...
    def close(self) -> None: ...


class NullBus:
    """No hardware available: every servo is offline, nothing reports success."""

    def ping(self, _servo_id):
        return False

    def read(self, _servo_id, _address, _length):
        return None

    def write1(self, _servo_id, _address, _value):
        return False

    def write2(self, _servo_id, _address, _value):
        return False

    def close(self):
        pass


class SdkBus:
    """Real bus through feetech-servo-sdk (Python module `scservo_sdk`)."""

    def __init__(self, port_name: str, baud_rate: int):
        from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
        self._success = COMM_SUCCESS
        self._port = PortHandler(port_name)
        self._packets = PacketHandler(0)    # 0 = little-endian, STS/SMS series
        if not self._port.openPort() or not self._port.setBaudRate(baud_rate):
            raise OSError(f'cannot open {port_name} at {baud_rate} baud')

    def ping(self, servo_id):
        _, result, _ = self._packets.ping(self._port, servo_id)
        return result == self._success

    def read(self, servo_id, address, length):
        data, result, _ = self._packets.readTxRx(self._port, servo_id, address, length)
        return bytes(data) if result == self._success and len(data) == length else None

    def write1(self, servo_id, address, value):
        # The status byte is ignored here: a voltage warning must not fail a write.
        result, _ = self._packets.write1ByteTxRx(self._port, servo_id, address, value)
        return result == self._success

    def write2(self, servo_id, address, value):
        result, _ = self._packets.write2ByteTxRx(self._port, servo_id, address, value)
        return result == self._success

    def close(self):
        self._port.closePort()


class ServoRuntime:
    def __init__(self, actuator: 'Actuator'):
        self.actuator = actuator
        self.online = False
        self.torque_enabled = False
        self.telemetry: Optional[Telemetry] = None
        self.read_failures = 0


@dataclass(frozen=True)
class MoveHandle:
    servo_id: int
    target_deg: float
    deadline: float


@dataclass(frozen=True)
class MoveStatus:
    done: bool
    success: bool = False
    final_deg: float = 0.0
    message: str = ''
    telemetry: Optional[Telemetry] = None


class St3215Driver:
    """All servos of one bus. Every bus transaction goes through one lock."""

    def __init__(self, actuators: Iterable['Actuator'], bus: Bus,
                 clock: Callable[[], float] = time.monotonic, max_read_failures: int = 5):
        self.bus = bus
        self.clock = clock
        self.max_read_failures = max_read_failures
        self.servos = {a.id: ServoRuntime(a) for a in actuators}
        self._lock = threading.RLock()

    def init_servo(self, servo_id: int) -> tuple[bool, str]:
        """Bring one servo up without it moving: goal = present position, then torque on."""
        runtime = self.servos[servo_id]
        with self._lock:
            runtime.online = runtime.torque_enabled = False
            runtime.read_failures = 0
            if not self.bus.ping(servo_id):
                return False, 'no response'
            if not self.bus.write1(servo_id, REG_TORQUE_ENABLE, 0):
                return False, 'cannot disable torque'
            data = self.bus.read(servo_id, REG_PRESENT_POSITION, TELEMETRY_LENGTH)
            if data is None:
                return False, 'cannot read position'
            telemetry = parse_telemetry(data)
            if not 0 <= telemetry.position_steps <= MAX_STEP:
                return False, f'unexpected position {telemetry.position_steps} steps'
            actuator = runtime.actuator
            ok = (self.bus.write2(servo_id, REG_GOAL_POSITION, telemetry.position_steps)
                  and self.bus.write2(servo_id, REG_GOAL_SPEED, speed_to_steps(actuator.max_speed_deg_s))
                  and self.bus.write2(servo_id, REG_TORQUE_LIMIT,
                                      torque_pct_to_register(actuator.torque_pct))
                  and self.bus.write1(servo_id, REG_TORQUE_ENABLE, 1))
            if not ok:
                return False, 'configuration write failed'
            runtime.telemetry = telemetry
            runtime.online = runtime.torque_enabled = True
            message = f'online at {telemetry.position_deg:.1f} deg, {telemetry.voltage_v:.1f} V'
            force = self.bus.read(servo_id, REG_MIN_STARTING_FORCE, 2)
            if force is not None:
                value = force[0] | force[1] << 8
                if value != DEFAULT_MIN_STARTING_FORCE:
                    message += (f'; WARNING: EEPROM minimum starting force is {value}, '
                                f'factory value is {DEFAULT_MIN_STARTING_FORCE}')
            return True, message

    def read(self, servo_id: int) -> Optional[Telemetry]:
        runtime = self.servos[servo_id]
        with self._lock:
            data = self.bus.read(servo_id, REG_PRESENT_POSITION, TELEMETRY_LENGTH)
            if data is None:
                runtime.read_failures += 1
                if runtime.read_failures >= self.max_read_failures:
                    runtime.online = runtime.torque_enabled = False
                return None
            runtime.read_failures = 0
            runtime.telemetry = parse_telemetry(data)
            return runtime.telemetry

    def begin_move(self, servo_id: int, target_deg: float,
                   speed_deg_s: float = 0.0) -> tuple[Optional[MoveHandle], str]:
        """Start a move. speed 0 = this actuator's configured maximum."""
        runtime = self.servos.get(servo_id)
        if runtime is None:
            return None, f'servo {servo_id} is not configured'
        actuator = runtime.actuator
        if not actuator.min_deg <= target_deg <= actuator.max_deg:
            return None, (f'{actuator.name}: {target_deg:.1f} deg is outside limits '
                          f'[{actuator.min_deg:g}, {actuator.max_deg:g}]')
        if speed_deg_s < 0:
            return None, f'{actuator.name}: speed must not be negative'
        speed = actuator.max_speed_deg_s if speed_deg_s == 0 else min(speed_deg_s, actuator.max_speed_deg_s)
        with self._lock:
            if not runtime.online or not runtime.torque_enabled:
                return None, f'{actuator.name}: not online'
            telemetry = self.read(servo_id)
            if telemetry is None:
                return None, f'{actuator.name}: cannot read position'
            if not (self.bus.write2(servo_id, REG_GOAL_SPEED, speed_to_steps(speed))
                    and self.bus.write2(servo_id, REG_GOAL_POSITION, deg_to_steps(target_deg))):
                return None, f'{actuator.name}: command write failed'
        travel_s = abs(target_deg - telemetry.position_deg) / speed
        return MoveHandle(servo_id, target_deg, self.clock() + travel_s + actuator.timeout_s), 'OK'

    def poll_move(self, move: MoveHandle) -> MoveStatus:
        runtime = self.servos[move.servo_id]
        actuator = runtime.actuator
        telemetry = self.read(move.servo_id)
        if telemetry is None:
            last = runtime.telemetry.position_deg if runtime.telemetry else 0.0
            if not runtime.online:
                return MoveStatus(True, False, last, f'{actuator.name}: communication lost')
            if self.clock() >= move.deadline:
                return MoveStatus(True, False, last, f'{actuator.name}: no feedback before timeout')
            return MoveStatus(False)
        position = telemetry.position_deg
        if telemetry.status & FATAL_ERRORS:
            self.hold(move.servo_id)
            return MoveStatus(True, False, position,
                              f'{actuator.name}: servo error ({error_names(telemetry.status)})',
                              telemetry)
        if abs(position - move.target_deg) <= actuator.tolerance_deg:
            return MoveStatus(True, True, position, 'OK', telemetry)
        if self.clock() >= move.deadline:
            self.hold(move.servo_id)
            return MoveStatus(True, False, position,
                              f'{actuator.name}: blocked at {position:.1f} deg, target '
                              f'{move.target_deg:.1f} deg, {telemetry.current_ma:.0f} mA', telemetry)
        return MoveStatus(False, telemetry=telemetry)

    def hold(self, servo_id: int) -> bool:
        """Stop pushing: the goal becomes the present position."""
        with self._lock:
            telemetry = self.read(servo_id)
            if telemetry is None or not 0 <= telemetry.position_steps <= MAX_STEP:
                return False
            return self.bus.write2(servo_id, REG_GOAL_POSITION, telemetry.position_steps)

    def disable_all(self) -> None:
        """Torque off, then every servo needs init_servo again."""
        with self._lock:
            for servo_id, runtime in self.servos.items():
                if runtime.online:
                    self.bus.write1(servo_id, REG_TORQUE_ENABLE, 0)
                runtime.online = runtime.torque_enabled = False
