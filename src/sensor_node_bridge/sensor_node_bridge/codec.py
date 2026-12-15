"""CAN codec for the sensor node (STM32), from docs/sensor_node_interface.md. No ROS.

Little-endian, positions in int16 mm, yaw of spots / free boxes in 180/256 degree steps
(0-180 deg), ages in 0.1 s (255 = never / more than 25.4 s). The CAN ids are placeholders.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

# ---- CAN ids (placeholders, spec 1) ----
ID_POSE, ID_MAST, ID_CMD = 0x100, 0x101, 0x102          # Iota -> node
ID_HEARTBEAT, ID_EVENT = 0x180, 0x181                    # node -> Iota
ID_SPOT, ID_FREEBOX, ID_OBSTACLE = 0x1A0, 0x1B0, 0x1C0   # + index

# ---- heartbeat flags (byte 4) ----
POSE_DEGRADED, HOLDING, GRIPPER_SIDE_BLIND, OVERRUN = 1 << 0, 1 << 1, 1 << 2, 1 << 3
NO_MAST, NO_POSE, SMALL_ROBOT_MODE, TEAM = 1 << 4, 1 << 5, 1 << 6, 1 << 7

# ---- spot / free box states ----
UNSEEN, EMPTY, PENDING, BOX_1, BOX_2, BOX_3, PICKED, STANDING = range(8)
REAPPEARED = 0x80
HELD_UNKNOWN = 0xF

# ---- events ----
(HOLD_STARTED, HOLD_LOST, HELD_COUNT_CHANGED, SPOT_EMPTIED, BOX_REAPPEARED, SENSOR_FAULT,
 FREE_BOX_ADDED, FREE_BOX_REMOVED, DROP_CONFIRMED, DROP_FAILED) = range(1, 11)

# ---- commands (0x102 byte 0) ----
CMD_PICKED, CMD_RESET_TRACKS, CMD_EXPECT_HOLD, CMD_RELEASED = 1, 2, 3, 4
CMD_SET_SPOT, CMD_SET_MODE, CMD_FREE_BOX, CMD_SET_TEAM = 5, 6, 7, 8
CMD_NAMES = {'PICKED': 1, 'RESET_TRACKS': 2, 'EXPECT_HOLD': 3, 'RELEASED': 4,
             'SET_SPOT': 5, 'SET_MODE': 6, 'FREE_BOX': 7, 'SET_TEAM': 8}

OPPONENT, OBSTACLE = 1, 2

# Spec 3.1: index -> (name, x m, y m, long side direction deg)
SPOTS = [('hi_1', 0.75, 1.945, 0), ('hi_1_m', 2.25, 1.945, 180), ('hi_2', 1.25, 1.945, 0),
         ('hi_2_m', 1.75, 1.945, 180), ('lo_1', 0.75, 0.055, 0), ('lo_1_m', 2.25, 0.055, 180),
         ('lo_2', 1.25, 0.055, 0), ('lo_2_m', 1.75, 0.055, 180), ('mid_hi', 1.5, 1.5, 90),
         ('mid_lo', 1.5, 0.5, 90)]
N_SPOTS = len(SPOTS)


# ---- unit conversions ----
def mm(v_m: float) -> int:
    return max(-32768, min(32767, round(v_m * 1000)))


def yaw_to_byte(yaw_rad: float) -> int:
    """Long side direction (mod pi) -> 0..255 steps of 180/256 deg."""
    return round((yaw_rad % math.pi) / math.pi * 256) % 256


def byte_to_yaw(b: int) -> float:
    return b * math.pi / 256


def age_to_byte(age_s: float) -> int:
    return 255 if age_s < 0 or age_s > 25.4 else round(age_s * 10)


def byte_to_age(b: int) -> float:
    return -1.0 if b == 255 else b / 10


# ---- decoded records ----
@dataclass
class Heartbeat:
    seq: int = 0
    n_boxes: int = 0
    n_obstacles: int = 0
    sensor_ok: int = 0
    flags: int = 0
    held: int = HELD_UNKNOWN
    n_free: int = 0
    cpu_ms: float = 0.0
    odom_seq: int = 0


@dataclass
class Obstacle:
    id: int
    type: int
    x: float
    y: float
    r: float
    seen: bool = True
    hold_s: float = 0.0


@dataclass
class Spot:
    index: int
    state: int = UNSEEN
    reappeared: bool = False
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    age_s: float = -1.0


@dataclass
class FreeBox:
    id: int
    state: int
    x: float
    y: float
    yaw: float = 0.0
    age_s: float = -1.0
    in_opponent_zone: bool = False


@dataclass
class Event:
    event: int
    arg: int = 0
    seq: int = 0


@dataclass
class Pose:
    x: float
    y: float
    yaw: float
    odom_seq: int = 0
    flags: int = 0


@dataclass
class Mast:
    x: float
    y: float
    age_s: float
    valid: bool


@dataclass
class Command:
    cmd: int
    arg: int = 0
    state: int = 0                 # SET_SPOT: byte 2
    x: float = 0.0                 # RELEASED
    y: float = 0.0
    yaw: float = 0.0
    count: int = 0


# ---- encoders: each returns (can id, 8 bytes) ----
def encode_heartbeat(h: Heartbeat) -> tuple[int, bytes]:
    return ID_HEARTBEAT, struct.pack(
        '<8B', h.seq & 255, h.n_boxes, h.n_obstacles, h.sensor_ok, h.flags,
        (min(h.n_free, 15) << 4) | (h.held & 0xF), min(255, round(h.cpu_ms * 2)), h.odom_seq)


def encode_obstacle(n: int, o: Obstacle) -> tuple[int, bytes]:
    vis = 0x80 if o.seen else min(127, round(o.hold_s * 10))
    return ID_OBSTACLE + n, struct.pack('<BBhhBB', o.id, o.type, mm(o.x), mm(o.y),
                                        max(5, min(255, round(o.r * 100))), vis)


def encode_spot(s: Spot) -> tuple[int, bytes]:
    st = s.state | (REAPPEARED if s.reappeared else 0)
    return ID_SPOT + s.index, struct.pack('<BBhhBB', s.index, st, mm(s.x), mm(s.y),
                                          yaw_to_byte(s.yaw), age_to_byte(s.age_s))


def encode_free_box(n: int, b: FreeBox) -> tuple[int, bytes]:
    zone = 1 if b.in_opponent_zone else 0xF
    return ID_FREEBOX + n, struct.pack('<BBhhBB', b.id, (zone << 4) | b.state, mm(b.x), mm(b.y),
                                       yaw_to_byte(b.yaw), age_to_byte(b.age_s))


def encode_event(e: Event) -> tuple[int, bytes]:
    return ID_EVENT, struct.pack('<BBB5x', e.event, e.arg, e.seq & 255)


def encode_pose(p: Pose) -> tuple[int, bytes]:
    yaw = round(math.atan2(math.sin(p.yaw), math.cos(p.yaw)) * 1e4)
    return ID_POSE, struct.pack('<hhhBB', mm(p.x), mm(p.y), yaw, p.odom_seq, p.flags)


def encode_mast(m: Mast) -> tuple[int, bytes]:
    return ID_MAST, struct.pack('<hhBBH', mm(m.x), mm(m.y), min(255, round(m.age_s * 100)),
                                1 if m.valid else 0, 0)


def encode_command(c: Command) -> tuple[int, bytes]:
    if c.cmd == CMD_RELEASED:
        body = struct.pack('<BBhhBB', c.cmd, 0, mm(c.x), mm(c.y), yaw_to_byte(c.yaw), c.count)
    else:
        body = struct.pack('<BBB5x', c.cmd, c.arg, c.state)
    return ID_CMD, body


def encode_command_dict(d: dict) -> tuple[int, bytes]:
    """JSON form used on /sensors/command, e.g. {"cmd": "PICKED", "spot": 3}."""
    cmd = CMD_NAMES[str(d['cmd']).upper()]
    arg = int(d.get('spot', d.get('id', d.get('mode', d.get('team', d.get('arg', 0))))))
    return encode_command(Command(cmd, arg, int(d.get('state', 0)), float(d.get('x', 0.0)),
                                  float(d.get('y', 0.0)), float(d.get('yaw', 0.0)),
                                  int(d.get('count', 0))))


# ---- decoder ----
def decode(can_id: int, data: bytes):
    """Decode one frame (either direction); None for an unknown id.

    Free box and obstacle frames return `(n, record)`, n being the 0x1B0+n / 0x1C0+n offset.
    Spot frames return a Spot (its index is in the payload).
    """
    d = bytes(data).ljust(8, b'\0')[:8]
    if can_id == ID_HEARTBEAT:
        seq, nb, no, ok, fl, held, cpu, odo = struct.unpack('<8B', d)
        return Heartbeat(seq, nb, no, ok, fl, held & 0xF, held >> 4, cpu / 2, odo)
    if can_id == ID_EVENT:
        ev, arg, seq = struct.unpack('<BBB5x', d)
        return Event(ev, arg, seq)
    if ID_SPOT <= can_id < ID_SPOT + 16:
        k, st, x, y, yaw, age = struct.unpack('<BBhhBB', d)
        return Spot(k, st & 0x7F, bool(st & REAPPEARED), x / 1000, y / 1000,
                    byte_to_yaw(yaw), byte_to_age(age))
    if ID_FREEBOX <= can_id < ID_FREEBOX + 16:
        i, zs, x, y, yaw, age = struct.unpack('<BBhhBB', d)
        return can_id - ID_FREEBOX, FreeBox(i, zs & 0xF, x / 1000, y / 1000, byte_to_yaw(yaw),
                                            byte_to_age(age), (zs >> 4) == 1)
    if ID_OBSTACLE <= can_id < ID_OBSTACLE + 16:
        i, t, x, y, r, vis = struct.unpack('<BBhhBB', d)
        return can_id - ID_OBSTACLE, Obstacle(i, t, x / 1000, y / 1000, r / 100,
                                              bool(vis & 0x80), (vis & 0x7F) / 10)
    if can_id == ID_POSE:
        x, y, yaw, odo, fl = struct.unpack('<hhhBB', d)
        return Pose(x / 1000, y / 1000, yaw / 1e4, odo, fl)
    if can_id == ID_MAST:
        x, y, age, valid, _ = struct.unpack('<hhBBH', d)
        return Mast(x / 1000, y / 1000, age / 100, bool(valid))
    if can_id == ID_CMD:
        cmd, arg, st = struct.unpack('<BBB5x', d)
        if cmd == CMD_RELEASED:
            _, _, x, y, yaw, count = struct.unpack('<BBhhBB', d)
            return Command(cmd, 0, 0, x / 1000, y / 1000, byte_to_yaw(yaw), count)
        return Command(cmd, arg, st)
    return None


# ---- aggregator ----
def nominal_spots() -> dict[int, Spot]:
    return {k: Spot(k, UNSEEN, False, x, y, math.radians(th) % math.pi)
            for k, (_, x, y, th) in enumerate(SPOTS)}


@dataclass
class SensorState:
    """Latest picture of the node, rebuilt from decoded frames.

    - `obstacles` is replaced as a whole at each heartbeat: the 0x1C0+n frames that follow are
      collected and the list is committed once `n_obstacles` of them arrived (or, if the next
      heartbeat comes first, with what arrived). Never merged across cycles.
    - `spots`: all 10, updated by 0x1A0+k frames.
    - `free_boxes`: updated by 0x1B0+n frames; removed on FREE_BOX_REMOVED, or when absent from
      2 consecutive full refreshes. A refresh is complete when the distinct ids received since
      the last one reach the heartbeat's free box count; a count of 0 clears the list.
    The `*_version` counters increase whenever the matching data changes.
    """
    heartbeat: Heartbeat = field(default_factory=Heartbeat)
    obstacles: list[Obstacle] = field(default_factory=list)
    spots: dict[int, Spot] = field(default_factory=nominal_spots)
    free_boxes: dict[int, FreeBox] = field(default_factory=dict)
    heartbeat_version: int = 0
    obstacles_version: int = 0
    spots_version: int = 0
    free_version: int = 0
    _pending: list[Obstacle] = field(default_factory=list)
    _expected: int = 0
    _round: set[int] = field(default_factory=set)
    _missed: dict[int, int] = field(default_factory=dict)

    def feed(self, can_id: int, data: bytes) -> list[Event]:
        """Take one frame; returns the events it carried (0 or 1)."""
        rec = decode(can_id, data)
        if isinstance(rec, Heartbeat):
            self._on_heartbeat(rec)
        elif isinstance(rec, Event):
            if rec.event == FREE_BOX_REMOVED:
                self._drop_free_box(rec.arg)
            return [rec]
        elif isinstance(rec, Spot):
            if 0 <= rec.index < N_SPOTS and self.spots[rec.index] != rec:
                self.spots[rec.index] = rec
                self.spots_version += 1
        elif isinstance(rec, tuple) and isinstance(rec[1], FreeBox):
            self._on_free_box(rec[1])
        elif isinstance(rec, tuple) and isinstance(rec[1], Obstacle):
            if len(self._pending) < self._expected:
                self._pending.append(rec[1])
                if len(self._pending) == self._expected:
                    self._commit_obstacles()
        return []

    def _commit_obstacles(self) -> None:
        self.obstacles, self._pending, self._expected = self._pending, [], 0
        self.obstacles_version += 1

    def _on_heartbeat(self, hb: Heartbeat) -> None:
        if self._pending:
            self._commit_obstacles()
        self.heartbeat = hb
        self.heartbeat_version += 1
        self._pending, self._expected = [], hb.n_obstacles
        if hb.n_obstacles == 0:
            self.obstacles = []
            self.obstacles_version += 1
        if hb.n_free == 0 and self.free_boxes:
            self.free_boxes.clear()
            self._missed.clear()
            self.free_version += 1

    def _on_free_box(self, box: FreeBox) -> None:
        if self.free_boxes.get(box.id) != box:
            self.free_boxes[box.id] = box
            self.free_version += 1
        self._round.add(box.id)
        if len(self._round) >= self.heartbeat.n_free:
            for i in list(self.free_boxes):
                self._missed[i] = 0 if i in self._round else self._missed.get(i, 0) + 1
                if self._missed[i] >= 2:
                    self._drop_free_box(i)
            self._round.clear()

    def _drop_free_box(self, box_id: int) -> None:
        if self.free_boxes.pop(box_id, None) is not None:
            self.free_version += 1
        self._missed.pop(box_id, None)
