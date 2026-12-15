"""Phase 2: ST3215 registers, conversions, limits, failures, without hardware."""

from pathlib import Path

import pytest

from feetech_node.mock_bus import MockBus
from feetech_node.st3215 import (
    ERR_OVERLOAD, ERR_VOLTAGE, FIRST_SRAM_REGISTER, REG_GOAL_POSITION, REG_GOAL_SPEED,
    REG_PRESENT_CURRENT, REG_PRESENT_POSITION, REG_TORQUE_ENABLE, REG_TORQUE_LIMIT,
    NullBus, St3215Driver, decode_current_ma, decode_sign_magnitude, deg_to_steps,
    parse_telemetry, speed_to_steps, steps_to_deg, torque_pct_to_register,
)
from runtime_actuators.config import Config, FEETECH

CONFIG = Path(__file__).resolve().parents[2] / 'robot_actuators' / 'config'
GRIP_A = 4       # face1.grip_a: limits 40-150, tolerance 3, grip = 120, torque 50 %


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


@pytest.fixture
def rig():
    config = Config.load(CONFIG / 'actuators.yaml', CONFIG / 'actions.yaml')
    actuators = [a for a in config.actuators.values() if a.driver == FEETECH]
    clock = Clock()
    bus = MockBus({a.id: deg_to_steps((a.min_deg + a.max_deg) / 2) for a in actuators}, clock)
    driver = St3215Driver(actuators, bus, clock)
    for actuator in actuators:
        assert driver.init_servo(actuator.id)[0]
    return driver, bus, clock


def run(driver, clock, move, dt=0.01):
    for _ in range(2000):
        clock.now += dt
        status = driver.poll_move(move)
        if status.done:
            return status
    raise AssertionError('move never finished')


def test_register_addresses_match_the_st3215_table():
    assert (REG_TORQUE_ENABLE, REG_GOAL_POSITION, REG_GOAL_SPEED, REG_TORQUE_LIMIT) == (40, 42, 46, 48)
    assert (REG_PRESENT_POSITION, REG_PRESENT_CURRENT) == (56, 69)


def test_conversions():
    assert deg_to_steps(90.0) == 1024
    assert deg_to_steps(360.0) == 4095
    assert steps_to_deg(2048) == pytest.approx(180.0)
    assert speed_to_steps(180.0) == 2048
    assert speed_to_steps(1000.0) == 3400
    assert speed_to_steps(0.0) == 1            # register 0 would mean maximum speed
    assert torque_pct_to_register(50) == 500
    assert decode_sign_magnitude(0x8000 | 25) == -25
    assert decode_current_ma(100) == 650.0
    assert decode_current_ma(0x8000 | 100) == 650.0
    assert decode_current_ma(0x10000 - 100) == 650.0


def test_telemetry_block_decoding():
    data = bytearray(15)
    data[0:2] = (1024).to_bytes(2, 'little')
    data[2:4] = (0x8000 | 512).to_bytes(2, 'little')
    data[6], data[7], data[9], data[10] = 74, 41, ERR_OVERLOAD, 1
    data[13:15] = (40).to_bytes(2, 'little')
    t = parse_telemetry(bytes(data))
    assert t.position_deg == pytest.approx(90.0) and t.speed_deg_s == pytest.approx(-45.0)
    assert (t.voltage_v, t.temperature_c, t.status, t.moving, t.current_ma) == (7.4, 41, ERR_OVERLOAD, True, 260.0)


def test_driver_never_writes_eeprom(rig):
    driver, bus, clock = rig
    move, _ = driver.begin_move(GRIP_A, 120.0)
    run(driver, clock, move)
    driver.hold(GRIP_A)
    driver.disable_all()
    assert bus.writes and all(address >= FIRST_SRAM_REGISTER for _, address, _ in bus.writes)


def test_init_holds_position_before_enabling_torque(rig):
    driver, bus, clock = rig
    bus.writes.clear()
    start = round(bus.servos[GRIP_A].position)
    assert driver.init_servo(GRIP_A)[0]
    addresses = [(address, value) for _, address, value in bus.writes]
    assert addresses[0] == (REG_TORQUE_ENABLE, 0)
    assert addresses.index((REG_GOAL_POSITION, start)) < addresses.index((REG_TORQUE_ENABLE, 1))
    assert (REG_TORQUE_LIMIT, 500) in addresses
    clock.now += 1.0
    assert driver.read(GRIP_A).position_steps == start


def test_changed_starting_force_is_reported(rig):
    driver, bus, _ = rig
    bus.servos[GRIP_A].min_starting_force = 1
    ok, message = driver.init_servo(GRIP_A)
    assert ok and 'minimum starting force is 1' in message


def test_missing_servo_stays_offline(rig):
    driver, bus, _ = rig
    bus.offline.add(GRIP_A)
    ok, message = driver.init_servo(GRIP_A)
    assert not ok and message == 'no response' and not driver.servos[GRIP_A].online
    assert driver.begin_move(GRIP_A, 100.0)[0] is None


def test_no_hardware_never_reports_success(rig):
    driver, _, _ = rig
    actuators = [r.actuator for r in driver.servos.values()]
    null = St3215Driver(actuators, NullBus())
    assert not null.init_servo(GRIP_A)[0]
    assert null.begin_move(GRIP_A, 100.0)[0] is None


def test_move_reaches_target(rig):
    driver, _, clock = rig
    move, message = driver.begin_move(GRIP_A, 120.0, 100.0)
    assert message == 'OK'
    status = run(driver, clock, move)
    assert status.success and abs(status.final_deg - 120.0) <= 3.0


@pytest.mark.parametrize('target', [39.9, 150.1])
def test_target_outside_limits_is_refused_and_sends_nothing(rig, target):
    driver, bus, _ = rig
    bus.writes.clear()
    move, message = driver.begin_move(GRIP_A, target)
    assert move is None and 'outside limits' in message and not bus.writes


def test_speed_uses_the_actuator_maximum(rig):
    driver, bus, _ = rig
    for requested in (0.0, 5000.0):
        bus.writes.clear()
        driver.begin_move(GRIP_A, 100.0, requested)
        assert (GRIP_A, REG_GOAL_SPEED, speed_to_steps(280.0)) in bus.writes


def test_blocked_servo_fails_and_stops_pushing(rig):
    driver, bus, clock = rig
    bus.set_contact(GRIP_A, 105.0, 900.0)
    move, _ = driver.begin_move(GRIP_A, 120.0, 100.0)
    status = run(driver, clock, move)
    # current is reported in 6.5 mA steps: 900 mA reads 897 mA
    assert not status.success and 'blocked at' in status.message and '897 mA' in status.message
    assert clock.now == pytest.approx(move.deadline, abs=0.02)
    assert bus.servos[GRIP_A].goal == deg_to_steps(105.0)


def test_grab_with_a_box_and_empty_grab_are_distinct(rig):
    driver, bus, clock = rig
    limit = driver.servos[GRIP_A].actuator.min_grip_current_ma
    bus.set_contact(GRIP_A, 119.0, 351.0)
    status = run(driver, clock, driver.begin_move(GRIP_A, 120.0)[0])
    clock.now += 0.05
    assert status.success and driver.read(GRIP_A).current_ma >= limit
    empty = 5
    status = run(driver, clock, driver.begin_move(empty, 120.0)[0])
    clock.now += 0.05
    assert status.success and driver.read(empty).current_ma < limit


def test_lost_communication_fails_the_move(rig):
    driver, bus, clock = rig
    move, _ = driver.begin_move(GRIP_A, 120.0, 10.0)
    bus.offline.add(GRIP_A)
    status = run(driver, clock, move)
    assert not status.success and 'communication lost' in status.message
    assert not driver.servos[GRIP_A].online


def test_overload_fails_but_a_voltage_warning_does_not(rig):
    driver, bus, clock = rig
    bus.servos[GRIP_A].status = ERR_VOLTAGE
    assert run(driver, clock, driver.begin_move(GRIP_A, 120.0)[0]).success
    bus.servos[GRIP_A].status = ERR_OVERLOAD
    status = run(driver, clock, driver.begin_move(GRIP_A, 60.0)[0])
    assert not status.success and 'overload' in status.message


def test_disable_all_requires_a_new_init(rig):
    driver, bus, _ = rig
    driver.disable_all()
    assert not bus.servos[GRIP_A].torque and not driver.servos[GRIP_A].online
    assert driver.begin_move(GRIP_A, 100.0)[0] is None
    assert driver.init_servo(GRIP_A)[0] and bus.servos[GRIP_A].torque
