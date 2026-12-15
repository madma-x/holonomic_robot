import random

import pytest

from rp2040_bridge import protocol as p
from rp2040_bridge.clock_sync import ClockSync

MESSAGES = [
    p.Config(pumps=[(1, 0, 0), (2, 0, 1)], pwm=[(0, 500, 2500)], cord_pin=28,
             cord_pulled_level=1, cord_debounce_ms=50, match_total_ms=100000),
    p.Config(),
    p.PumpCmd(3, True),
    p.PwmCmd(1, 1500),
    p.Heartbeat(),
    p.Status(123456789012, 0b101, 0x0A, 0x03, 7, 0xDEADBEEF),
    p.Event(42, p.EV_MATCH_PUMPS_OFF, 14),
    p.Pose(99, 1.5, -0.25, 3.0, 0.5, 2, 0.0625),
    p.Ack(200, False),
    p.MatchStart(12345),
    p.MatchReset(),
    p.Log('héllo'),
]


@pytest.mark.parametrize('data', [b'', b'\x00', b'\x00\x00', b'abc', b'\x00a\x00',
                                  bytes(range(256)), b'\x01' * 254, b'\x01' * 255,
                                  b'\x01' * 600, b'\x00' * 300])
def test_cobs_round_trip(data):
    enc = p.cobs_encode(data)
    assert 0 not in enc
    assert p.cobs_decode(enc) == data


def test_cobs_random_round_trip():
    rng = random.Random(1)
    for _ in range(200):
        data = bytes(rng.choice([0, 1, 255, rng.randrange(256)])
                     for _ in range(rng.randrange(0, 700)))
        assert p.cobs_decode(p.cobs_encode(data)) == data


def test_crc_known_value():
    assert p.crc16_ccitt(b'123456789') == 0x29B1


@pytest.mark.parametrize('msg', MESSAGES, ids=lambda m: type(m).__name__)
def test_message_round_trip(msg):
    frame = p.encode_frame(msg, 7)
    assert frame.endswith(b'\x00') and 0 not in frame[:-1]
    dec = p.FrameDecoder()
    assert dec.feed(frame) == [(7, msg)]


def test_pose_float_values():
    (_, pose), = p.FrameDecoder().feed(p.encode_frame(MESSAGES[7], 0))
    assert pose.x == 1.5 and pose.quality == 0.5


def test_config_hash_is_crc32_of_payload():
    import zlib
    cfg = MESSAGES[0]
    assert cfg.hash() == zlib.crc32(cfg.pack())


def test_bad_crc_dropped_and_counted():
    frame = bytearray(p.encode_frame(p.PumpCmd(1, True), 0))
    frame[2] ^= 0x10
    dec = p.FrameDecoder()
    assert dec.feed(bytes(frame)) == []
    assert dec.crc_errors == 1


def test_resync_after_garbage():
    dec = p.FrameDecoder()
    good = p.encode_frame(p.Heartbeat(), 3)
    # garbage glued to a frame ruins only that frame; the delimiter resyncs
    assert dec.feed(b'\x12\x34\x56' + good) == []
    assert dec.crc_errors == 1
    assert [m for _, m in dec.feed(good + b'\x00\x00' + good)] == [p.Heartbeat()] * 2


def test_split_feed_and_overflow():
    dec = p.FrameDecoder()
    frame = p.encode_frame(p.Log('x' * 300), 1)
    out = []
    for i in range(0, len(frame), 7):
        out += dec.feed(frame[i:i + 7])
    assert len(out) == 1
    dec.feed(b'\x01' * 5000 + b'\x00')
    assert dec.crc_errors == 1
    assert dec.feed(p.encode_frame(p.Heartbeat(), 0))


def test_clock_sync_min_over_window():
    cs = ClockSync(window_s=10.0)
    assert not cs.valid
    cs.update(1_000_000, 101.0)          # offset 100.0
    cs.update(2_000_000, 102.05)         # offset 100.05 (delayed)
    assert cs.offset == pytest.approx(100.0)
    assert cs.to_host(3_000_000) == pytest.approx(103.0)
    cs.update(20_000_000, 120.3)         # old samples expire
    assert cs.offset == pytest.approx(100.3)
