"""Frame layouts written straight from docs/sensor_node_interface.md, not from the codec."""
import math
from pathlib import Path

import pytest
import yaml

from sensor_node_bridge import codec as c


def b(hex_str: str) -> bytes:
    return bytes.fromhex(hex_str)


def test_heartbeat():
    hb = c.decode(0x180, b('05 03 02 3F 02 5F 0A 07'))
    assert (hb.seq, hb.n_boxes, hb.n_obstacles, hb.sensor_ok) == (5, 3, 2, 0x3F)
    assert hb.flags == c.HOLDING and hb.held == 15 and hb.n_free == 5
    assert hb.cpu_ms == 5.0 and hb.odom_seq == 7
    assert c.encode_heartbeat(hb) == (0x180, b('05 03 02 3F 02 5F 0A 07'))


def test_obstacle():
    n, o = c.decode(0x1C1, b('07 01 DC 05 38 FF 0C 80'))
    assert n == 1 and (o.id, o.type) == (7, c.OPPONENT)
    assert (o.x, o.y, o.r, o.seen) == (1.5, -0.2, 0.12, True)
    assert c.encode_obstacle(1, o) == (0x1C1, b('07 01 DC 05 38 FF 0C 80'))
    _, held = c.decode(0x1C0, b('01 02 00 00 00 00 05 19'))
    assert not held.seen and held.hold_s == 2.5 and held.r == 0.05


def test_spot():
    s = c.decode(0x1A3, b('03 85 D6 06 99 07 80 FF'))
    assert (s.index, s.state, s.reappeared) == (3, c.BOX_3, True)
    assert (s.x, s.y) == (1.75, 1.945) and s.age_s == -1.0
    assert s.yaw == pytest.approx(math.pi / 2)
    assert c.encode_spot(s) == (0x1A3, b('03 85 D6 06 99 07 80 FF'))


def test_free_box():
    n, f = c.decode(0x1B2, b('04 14 F4 01 B0 04 00 0C'))
    assert n == 2 and (f.id, f.state, f.in_opponent_zone) == (4, c.BOX_2, True)
    assert (f.x, f.y, f.yaw, f.age_s) == (0.5, 1.2, 0.0, 1.2)
    assert c.encode_free_box(2, f) == (0x1B2, b('04 14 F4 01 B0 04 00 0C'))
    _, g = c.decode(0x1B0, b('01 F7 00 00 00 00 00 FF'))
    assert not g.in_opponent_zone and g.state == c.STANDING


def test_event():
    e = c.decode(0x181, b('04 02 09 00 00 00 00 00'))
    assert (e.event, e.arg, e.seq) == (c.SPOT_EMPTIED, 2, 9)
    assert c.encode_event(e) == (0x181, b('04 02 09 00 00 00 00 00'))


def test_pose_and_mast():
    p = c.decode(0x100, b('E8 03 F4 01 5C 3D 00 01'))
    assert (p.x, p.y, p.odom_seq, p.flags) == (1.0, 0.5, 0, 1)
    assert p.yaw == pytest.approx(1.5708)
    assert c.encode_pose(c.Pose(1.0, 0.5, 1.5708, 0, 1)) == (0x100, b('E8 03 F4 01 5C 3D 00 01'))
    # negative yaw wraps to -pi..pi
    assert c.decode(*c.encode_pose(c.Pose(0, 0, 3 * math.pi / 2))).yaw == pytest.approx(-math.pi / 2, abs=1e-3)
    m = c.decode(0x101, b('D0 07 E8 03 05 01 00 00'))
    assert (m.x, m.y, m.age_s, m.valid) == (2.0, 1.0, 0.05, True)
    assert c.encode_mast(m) == (0x101, b('D0 07 E8 03 05 01 00 00'))


def test_commands():
    cases = {
        '01 03 00 00 00 00 00 00': c.Command(c.CMD_PICKED, 3),
        '02 00 00 00 00 00 00 00': c.Command(c.CMD_RESET_TRACKS),
        '03 00 00 00 00 00 00 00': c.Command(c.CMD_EXPECT_HOLD),
        '05 02 01 00 00 00 00 00': c.Command(c.CMD_SET_SPOT, 2, c.EMPTY),
        '06 01 00 00 00 00 00 00': c.Command(c.CMD_SET_MODE, 1),
        '07 04 00 00 00 00 00 00': c.Command(c.CMD_FREE_BOX, 4),
        '08 01 00 00 00 00 00 00': c.Command(c.CMD_SET_TEAM, 1),
    }
    for hex_str, cmd in cases.items():
        assert c.encode_command(cmd) == (0x102, b(hex_str))
        assert c.decode(0x102, b(hex_str)) == cmd
    rel = c.decode(0x102, b('04 00 90 01 B0 04 80 03'))
    assert (rel.cmd, rel.x, rel.y, rel.count) == (c.CMD_RELEASED, 0.4, 1.2, 3)
    assert rel.yaw == pytest.approx(math.pi / 2)
    assert c.encode_command(rel) == (0x102, b('04 00 90 01 B0 04 80 03'))


def test_command_dict():
    assert c.encode_command_dict({'cmd': 'PICKED', 'spot': 3}) == (0x102, b('01 03 00 00 00 00 00 00'))
    assert c.encode_command_dict({'cmd': 'RELEASED', 'x': 0.4, 'y': 1.2, 'yaw': 1.5708, 'count': 3}) \
        == (0x102, b('04 00 90 01 B0 04 80 03'))
    assert c.encode_command_dict({'cmd': 'SET_SPOT', 'spot': 2, 'state': 1})[1][:3] == b('05 02 01')


def test_yaw_and_age_conversions():
    assert c.yaw_to_byte(0) == 0 and c.yaw_to_byte(math.pi / 2) == 128
    assert c.yaw_to_byte(-math.pi / 2) == 128          # long side direction is modulo pi
    assert c.yaw_to_byte(math.pi - 1e-6) == 0          # rounds up to 256 -> wraps to 0
    assert c.byte_to_yaw(64) == pytest.approx(math.pi / 4)
    assert c.age_to_byte(-1) == 255 and c.age_to_byte(30) == 255 and c.age_to_byte(25.4) == 254
    assert c.age_to_byte(0) == 0 and c.age_to_byte(1.2) == 12
    assert c.byte_to_age(255) == -1.0 and c.byte_to_age(254) == pytest.approx(25.4)


def test_spot_mapping():
    cfg = yaml.safe_load((Path(__file__).parents[1] / 'config' / 'bridge.yaml').read_text())
    p = cfg['sensor_node_bridge']['ros__parameters']
    assert p['spot_names'] == [name for name, *_ in c.SPOTS]
    assert len(p['spot_stacks']) == len(p['spot_labels']) == c.N_SPOTS
    assert (p['spot_stacks'][1], p['spot_labels'][1]) == ('B_hi_1', 'P9')
    assert (p['spot_stacks'][9], p['spot_labels'][9]) == ('mid_lo', 'P6')
    assert sorted(p['spot_labels']) == sorted(f'P{i}' for i in range(1, 11))


def hb_frame(n_obst=0, n_free=0, seq=0):
    return c.encode_heartbeat(c.Heartbeat(seq=seq, n_obstacles=n_obst, n_free=n_free))


def test_aggregator_obstacles_replaced_per_heartbeat():
    s = c.SensorState()
    s.feed(*hb_frame(n_obst=2))
    s.feed(*c.encode_obstacle(0, c.Obstacle(1, 1, 1.0, 1.0, 0.1)))
    assert s.obstacles == [] and s.obstacles_version == 0     # not complete yet
    s.feed(*c.encode_obstacle(1, c.Obstacle(2, 2, 2.0, 1.0, 0.1)))
    assert [o.id for o in s.obstacles] == [1, 2]
    s.feed(*hb_frame(n_obst=1, seq=1))
    s.feed(*c.encode_obstacle(0, c.Obstacle(3, 2, 0.5, 0.5, 0.1)))
    assert [o.id for o in s.obstacles] == [3]
    s.feed(*hb_frame(n_obst=0, seq=2))
    assert s.obstacles == []


def test_aggregator_spots_and_events():
    s = c.SensorState()
    assert len(s.spots) == 10 and all(sp.state == c.UNSEEN for sp in s.spots.values())
    assert s.spots[8].x == 1.5 and s.spots[8].yaw == pytest.approx(math.pi / 2)
    v = s.spots_version
    assert s.feed(*c.encode_spot(c.Spot(2, c.BOX_3, False, 1.25, 1.94, 0.0, 0.3))) == []
    assert s.spots[2].state == c.BOX_3 and s.spots_version == v + 1
    s.feed(*c.encode_spot(c.Spot(2, c.BOX_3, False, 1.25, 1.94, 0.0, 0.3)))
    assert s.spots_version == v + 1                                  # unchanged frame
    evs = s.feed(*c.encode_event(c.Event(c.HOLD_STARTED, 3, 7)))
    assert evs == [c.Event(c.HOLD_STARTED, 3, 7)]


def test_aggregator_free_boxes():
    s = c.SensorState()
    box = lambda i: c.FreeBox(i, c.BOX_1, 1.0 + i, 1.0)
    s.feed(*hb_frame(n_free=2))
    s.feed(*c.encode_free_box(0, box(1)))
    s.feed(*c.encode_free_box(1, box(2)))
    assert set(s.free_boxes) == {1, 2}
    # removed by event
    s.feed(*c.encode_event(c.Event(c.FREE_BOX_REMOVED, 1)))
    assert set(s.free_boxes) == {2}
    # box 3 appears, then is absent from 2 consecutive full refreshes (count says 1)
    s.feed(*hb_frame(n_free=2))
    s.feed(*c.encode_free_box(1, box(3)))
    assert set(s.free_boxes) == {2, 3}                               # round of 1 < 2: not complete
    s.feed(*hb_frame(n_free=1))
    s.feed(*c.encode_free_box(0, box(2)))                            # round {2,3} complete: 3 missed? no, seen
    assert set(s.free_boxes) == {2, 3}
    s.feed(*c.encode_free_box(0, box(2)))                            # round {2}: 3 missed once
    assert set(s.free_boxes) == {2, 3}
    s.feed(*c.encode_free_box(0, box(2)))                            # missed twice: removed
    assert set(s.free_boxes) == {2}
    s.feed(*hb_frame(n_free=0))
    assert s.free_boxes == {}
