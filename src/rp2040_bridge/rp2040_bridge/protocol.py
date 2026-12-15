"""Wire protocol between the Iota (host) and the RP2040 (no ROS imports).

Frame = COBS(packet) + 0x00, packet = type u8, seq u8, payload, crc16 (LE) over
type+seq+payload. See PROTOCOL.md for the full spec.
"""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass, field
from typing import ClassVar

MAX_FRAME = 1024

# EVENT kinds
EV_CORD_PULLED, EV_CORD_INSERTED, EV_POWER_CUT, EV_POWER_RESTORED, EV_I2C_FAULT, \
    EV_MATCH_PUMPS_OFF = range(1, 7)

# STATUS flags
FLAG_POWER_ON = 0x01
FLAG_CORD_INSERTED = 0x02
FLAG_MATCH_TIMER = 0x04


class ProtocolError(ValueError):
    """Raised for any malformed frame, packet or payload."""


def cobs_encode(data: bytes) -> bytes:
    """COBS-encode `data` (output contains no zero byte)."""
    out = bytearray([0])
    code_idx, code = 0, 1
    for byte in data:
        if byte == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx, code = len(out), 1
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    """Decode a COBS block (without the trailing zero delimiter)."""
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise ProtocolError('zero byte inside COBS block')
        end = i + code
        if end > n:
            raise ProtocolError('COBS block truncated')
        out += data[i + 1:end]
        i = end
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC16-CCITT, poly 0x1021, init 0xFFFF, no reflection, no final xor."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


# ----------------------------------------------------------------- messages --

@dataclass
class Config:
    """CONFIG 0x01: everything the firmware needs to drive the hardware."""
    TYPE: ClassVar[int] = 0x01
    pumps: list[tuple[int, int, int]] = field(default_factory=list)  # (id, port, pin)
    pwm: list[tuple[int, int, int]] = field(default_factory=list)    # (channel, min_us, max_us)
    cord_pin: int = 28
    cord_pulled_level: int = 1
    cord_debounce_ms: int = 50
    match_total_ms: int = 100_000

    def pack(self) -> bytes:
        out = struct.pack('<B', len(self.pumps))
        for p in self.pumps:
            out += struct.pack('<BBB', *p)
        out += struct.pack('<B', len(self.pwm))
        for c in self.pwm:
            out += struct.pack('<BHH', *c)
        return out + struct.pack('<BBHI', self.cord_pin, self.cord_pulled_level,
                                 self.cord_debounce_ms, self.match_total_ms)

    @classmethod
    def unpack(cls, b: bytes) -> 'Config':
        pos = 0
        n = b[pos]
        pos += 1
        pumps = [struct.unpack_from('<BBB', b, pos + 3 * i) for i in range(n)]
        pos += 3 * n
        m = b[pos]
        pos += 1
        pwm = [struct.unpack_from('<BHH', b, pos + 5 * i) for i in range(m)]
        pos += 5 * m
        cord_pin, level, deb, total = struct.unpack_from('<BBHI', b, pos)
        if pos + 8 != len(b):
            raise ProtocolError('CONFIG length mismatch')
        return cls(pumps, pwm, cord_pin, level, deb, total)

    def hash(self) -> int:
        """config_hash reported back in STATUS: crc32 of the payload."""
        return zlib.crc32(self.pack())


@dataclass
class PumpCmd:
    """PUMP 0x02."""
    TYPE: ClassVar[int] = 0x02
    pump_id: int
    on: bool

    def pack(self) -> bytes:
        return struct.pack('<BB', self.pump_id, int(self.on))

    @classmethod
    def unpack(cls, b: bytes) -> 'PumpCmd':
        i, on = struct.unpack('<BB', b)
        return cls(i, bool(on))


@dataclass
class PwmCmd:
    """PWM 0x03: pulse_us 0 = output off."""
    TYPE: ClassVar[int] = 0x03
    channel: int
    pulse_us: int

    def pack(self) -> bytes:
        return struct.pack('<BH', self.channel, self.pulse_us)

    @classmethod
    def unpack(cls, b: bytes) -> 'PwmCmd':
        return cls(*struct.unpack('<BH', b))


@dataclass
class Heartbeat:
    """HEARTBEAT 0x04 (empty)."""
    TYPE: ClassVar[int] = 0x04

    def pack(self) -> bytes:
        return b''

    @classmethod
    def unpack(cls, b: bytes) -> 'Heartbeat':
        if b:
            raise ProtocolError('HEARTBEAT has payload')
        return cls()


@dataclass
class MatchStart:
    """MATCH_START 0x05: time already elapsed since the match start (host clock)."""
    TYPE: ClassVar[int] = 0x05
    elapsed_ms: int

    def pack(self) -> bytes:
        return struct.pack('<I', self.elapsed_ms)

    @classmethod
    def unpack(cls, b: bytes) -> 'MatchStart':
        return cls(*struct.unpack('<I', b))


@dataclass
class MatchReset:
    """MATCH_RESET 0x06 (empty): stop and clear the firmware match timer."""
    TYPE: ClassVar[int] = 0x06

    def pack(self) -> bytes:
        return b''

    @classmethod
    def unpack(cls, b: bytes) -> 'MatchReset':
        if b:
            raise ProtocolError('MATCH_RESET has payload')
        return cls()


@dataclass
class Status:
    """STATUS 0x81 at 50 Hz."""
    TYPE: ClassVar[int] = 0x81
    uptime_us: int
    flags: int
    pump_mask: int
    pwm_on_mask: int
    i2c_errors: int
    config_hash: int

    _FMT: ClassVar[str] = '<QBHHHI'

    @property
    def power_on(self) -> bool:
        return bool(self.flags & FLAG_POWER_ON)

    @property
    def cord_inserted(self) -> bool:
        return bool(self.flags & FLAG_CORD_INSERTED)

    @property
    def match_timer_running(self) -> bool:
        return bool(self.flags & FLAG_MATCH_TIMER)

    def pack(self) -> bytes:
        return struct.pack(self._FMT, self.uptime_us, self.flags, self.pump_mask,
                           self.pwm_on_mask, self.i2c_errors, self.config_hash)

    @classmethod
    def unpack(cls, b: bytes) -> 'Status':
        return cls(*struct.unpack(cls._FMT, b))


@dataclass
class Event:
    """EVENT 0x82."""
    TYPE: ClassVar[int] = 0x82
    uptime_us: int
    kind: int
    value: int = 0

    def pack(self) -> bytes:
        return struct.pack('<QBH', self.uptime_us, self.kind, self.value)

    @classmethod
    def unpack(cls, b: bytes) -> 'Event':
        return cls(*struct.unpack('<QBH', b))


@dataclass
class Pose:
    """POSE 0x83: Lighthouse pose solved on the RP2040, at capture time."""
    TYPE: ClassVar[int] = 0x83
    uptime_us: int
    x: float
    y: float
    yaw: float
    quality: float
    bases: int
    residual_m: float

    _FMT: ClassVar[str] = '<QffffBf'

    def pack(self) -> bytes:
        return struct.pack(self._FMT, self.uptime_us, self.x, self.y, self.yaw,
                           self.quality, self.bases, self.residual_m)

    @classmethod
    def unpack(cls, b: bytes) -> 'Pose':
        return cls(*struct.unpack(cls._FMT, b))


@dataclass
class Ack:
    """ACK 0x84: a refusal (ok=0) is followed by a LOG with the reason."""
    TYPE: ClassVar[int] = 0x84
    acked_seq: int
    ok: bool

    def pack(self) -> bytes:
        return struct.pack('<BB', self.acked_seq, int(self.ok))

    @classmethod
    def unpack(cls, b: bytes) -> 'Ack':
        seq, ok = struct.unpack('<BB', b)
        return cls(seq, bool(ok))


@dataclass
class Log:
    """LOG 0x85: utf-8 text."""
    TYPE: ClassVar[int] = 0x85
    text: str

    def pack(self) -> bytes:
        return self.text.encode('utf-8')

    @classmethod
    def unpack(cls, b: bytes) -> 'Log':
        return cls(b.decode('utf-8', errors='replace'))


Message = Config | PumpCmd | PwmCmd | Heartbeat | MatchStart | MatchReset | Status | Event | Pose | Ack | Log
_TYPES: dict[int, type] = {c.TYPE: c for c in
                           (Config, PumpCmd, PwmCmd, Heartbeat, MatchStart, MatchReset, Status, Event, Pose, Ack, Log)}


def encode_frame(msg: Message, seq: int) -> bytes:
    """Serialize a message into a complete frame (COBS + 0x00 delimiter)."""
    body = struct.pack('<BB', msg.TYPE, seq & 0xFF) + msg.pack()
    return cobs_encode(body + struct.pack('<H', crc16_ccitt(body))) + b'\x00'


def decode_packet(packet: bytes) -> tuple[int, Message]:
    """Check CRC and parse a decoded packet into (seq, message)."""
    if len(packet) < 4:
        raise ProtocolError('packet too short')
    body, crc = packet[:-2], struct.unpack('<H', packet[-2:])[0]
    if crc16_ccitt(body) != crc:
        raise ProtocolError('bad CRC')
    cls = _TYPES.get(body[0])
    if cls is None:
        raise ProtocolError(f'unknown type 0x{body[0]:02x}')
    try:
        return body[1], cls.unpack(body[2:])
    except (struct.error, IndexError) as exc:
        raise ProtocolError(f'bad payload: {exc}') from exc


class FrameDecoder:
    """Streaming decoder: resyncs on the next 0x00 and drops bad frames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._overflow = False
        self.frames = 0
        self.crc_errors = 0  # every dropped frame (CRC, COBS, type or length)

    def feed(self, data: bytes) -> list[tuple[int, Message]]:
        """Consume bytes, return the (seq, message) of every good frame."""
        out: list[tuple[int, Message]] = []
        for byte in data:
            if byte != 0:
                if len(self._buf) < MAX_FRAME:
                    self._buf.append(byte)
                else:
                    self._overflow = True
                continue
            raw, overflow = bytes(self._buf), self._overflow
            self._buf.clear()
            self._overflow = False
            if not raw and not overflow:
                continue  # empty frame: leading delimiter after resync
            try:
                if overflow:
                    raise ProtocolError('frame too long')
                out.append(decode_packet(cobs_decode(raw)))
                self.frames += 1
            except ProtocolError:
                self.crc_errors += 1
        return out
