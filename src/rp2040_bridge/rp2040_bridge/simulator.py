"""RP2040 firmware model (no ROS imports) plus the `rp2040_sim` pty server.

Behaviour modelled (see PROTOCOL.md):
- power cut (safety button) clears every pump and PWM output; release does NOT
  re-energize anything, and outputs cannot turn on while power is off;
- USB link loss (no heartbeat for 0.5 s) holds the outputs;
- a match timer (started by the cord pull edge or MATCH_START, cleared by
  MATCH_RESET) turns all pumps off once at its deadline; later PUMP ON works.
"""

from __future__ import annotations

import argparse
import errno
import os
import select
import time
import tty
from typing import Optional

from . import protocol as p

STATUS_PERIOD_S = 0.02
POSE_PERIOD_S = 0.05
HEARTBEAT_TIMEOUT_S = 0.5


class Rp2040Sim:
    """Pure-python firmware model driven by `feed()` and `tick()`."""

    def __init__(self, t0: float = 0.0) -> None:
        self._t0 = t0
        self._now = t0
        self._decoder = p.FrameDecoder()
        self._out = bytearray()
        self._tx_seq = 0
        self._next_status = t0
        self._next_pose = t0
        self.config: Optional[p.Config] = None
        self.power_on = True
        self.cord_inserted = True
        self.pump_mask = 0
        self.pwm_pulse: dict[int, int] = {}
        self.i2c_errors = 0
        self.link_up = True  # test hook: False = USB unplugged (bytes dropped both ways)
        self.heartbeat_lost = False
        self._last_heartbeat = t0
        self._deadline: Optional[float] = None  # match timer: pumps-off time
        self._pose: Optional[tuple[float, float, float, float, int, float]] = None

    # ---------------------------------------------------------- properties --

    @property
    def pwm_on_mask(self) -> int:
        return sum(1 << ch for ch, us in self.pwm_pulse.items() if us)

    @property
    def match_timer_running(self) -> bool:
        return self._deadline is not None

    @property
    def uptime_us(self) -> int:
        return int((self._now - self._t0) * 1e6)

    # ---------------------------------------------------------- test hooks --

    def press_safety(self) -> None:
        """Safety button pressed: power cut, outputs cleared."""
        if self.power_on:
            self.power_on = False
            self.pump_mask = 0
            self.pwm_pulse.clear()
            self._event(p.EV_POWER_CUT)

    def release_safety(self) -> None:
        """Safety button released: power back, outputs stay off."""
        if not self.power_on:
            self.power_on = True
            self._event(p.EV_POWER_RESTORED)

    def pull_cord(self) -> None:
        """Start cord pulled: starts the firmware match timer (if not running)."""
        if self.cord_inserted:
            self.cord_inserted = False
            if self._deadline is None:
                self._deadline = self._now + self._total_s()
            self._event(p.EV_CORD_PULLED)

    def insert_cord(self) -> None:
        """Start cord inserted again: resets the match timer."""
        if not self.cord_inserted:
            self.cord_inserted = True
            self._deadline = None
            self._event(p.EV_CORD_INSERTED)

    def set_pose(self, x: float, y: float, yaw: float, quality: float = 1.0,
                 bases: int = 2, residual_m: float = 0.002) -> None:
        """Start (or update) the periodic fake Lighthouse pose."""
        self._pose = (x, y, yaw, quality, bases, residual_m)

    # -------------------------------------------------------------- engine --

    def feed(self, data: bytes) -> None:
        """Bytes received from the host."""
        if not self.link_up:
            return
        for seq, msg in self._decoder.feed(data):
            self._handle(seq, msg)

    def tick(self, now_s: float) -> bytes:
        """Advance the model to `now_s`; return the bytes to send to the host."""
        self._now = now_s
        if self.link_up:
            lost = now_s - self._last_heartbeat > HEARTBEAT_TIMEOUT_S
            if lost != self.heartbeat_lost:
                self.heartbeat_lost = lost
                self._log('host heartbeat lost, holding outputs' if lost
                          else 'host heartbeat back')
        if self._deadline is not None and now_s >= self._deadline:
            self._deadline = None
            self._event(p.EV_MATCH_PUMPS_OFF, self.pump_mask)
            self.pump_mask = 0
        if now_s >= self._next_status:
            self._next_status = now_s + STATUS_PERIOD_S
            self._send(p.Status(self.uptime_us, self._flags(), self.pump_mask,
                                self.pwm_on_mask, self.i2c_errors,
                                self.config.hash() if self.config else 0))
        if self._pose is not None and now_s >= self._next_pose:
            self._next_pose = now_s + POSE_PERIOD_S
            self._send(p.Pose(self.uptime_us, *self._pose))
        out, self._out = bytes(self._out), bytearray()
        return out if self.link_up else b''

    # ------------------------------------------------------------ internals --

    def _flags(self) -> int:
        return ((p.FLAG_POWER_ON if self.power_on else 0)
                | (p.FLAG_CORD_INSERTED if self.cord_inserted else 0)
                | (p.FLAG_MATCH_TIMER if self.match_timer_running else 0))

    def _send(self, msg: p.Message) -> None:
        self._out += p.encode_frame(msg, self._tx_seq)
        self._tx_seq = (self._tx_seq + 1) & 0xFF

    def _event(self, kind: int, value: int = 0) -> None:
        self._send(p.Event(self.uptime_us, kind, value))

    def _log(self, text: str) -> None:
        self._send(p.Log(text))

    def _total_s(self) -> float:
        return (self.config.match_total_ms if self.config else p.Config().match_total_ms) / 1000.0

    def _ack(self, seq: int, refusal: Optional[str] = None) -> None:
        """ACK ok, or ACK ok=0 followed by a LOG with the reason."""
        self._send(p.Ack(seq, refusal is None))
        if refusal is not None:
            self._log(refusal)

    def _handle(self, seq: int, msg: p.Message) -> None:
        if isinstance(msg, p.Heartbeat):
            self._last_heartbeat = self._now
        elif isinstance(msg, p.Config):
            self.config = msg
            self._ack(seq)
        elif isinstance(msg, p.PumpCmd):
            self._ack(seq, self._set_pump(msg))
        elif isinstance(msg, p.PwmCmd):
            self._ack(seq, self._set_pwm(msg))
        elif isinstance(msg, p.MatchStart):
            self._deadline = self._now + max(0.0, self._total_s() - msg.elapsed_ms / 1000.0)
        elif isinstance(msg, p.MatchReset):
            self._deadline = None
        else:
            self._ack(seq, 'bad packet type')

    def _set_pump(self, msg: p.PumpCmd) -> Optional[str]:
        """Apply a PUMP command; returns the refusal reason or None."""
        if self.config is None or msg.pump_id not in {i for i, _, _ in self.config.pumps} \
                or msg.pump_id > 15:
            return f'pump {msg.pump_id}: unknown id'
        if not msg.on:
            self.pump_mask &= ~(1 << msg.pump_id)
        elif not self.power_on:
            return f'pump {msg.pump_id}: no power'
        else:
            self.pump_mask |= 1 << msg.pump_id
        return None

    def _set_pwm(self, msg: p.PwmCmd) -> Optional[str]:
        limits = {c: (lo, hi) for c, lo, hi in self.config.pwm} if self.config else {}
        if msg.channel not in limits or msg.channel > 15:
            return f'pwm {msg.channel}: unknown channel'
        if msg.pulse_us == 0:
            self.pwm_pulse.pop(msg.channel, None)
            return None
        if not self.power_on:
            return f'pwm {msg.channel}: no power'
        lo, hi = limits[msg.channel]
        if not lo <= msg.pulse_us <= hi:
            return f'pwm {msg.channel}: pulse {msg.pulse_us} out of range'
        self.pwm_pulse[msg.channel] = msg.pulse_us
        return None


# ---------------------------------------------------------------- pty server --

def main(argv: Optional[list[str]] = None) -> None:
    """`rp2040_sim`: serve the protocol on a pty in real time."""
    ap = argparse.ArgumentParser(description='RP2040 firmware simulator on a pty')
    ap.add_argument('--link', default='/tmp/rp2040_sim_tty',
                    help='symlink to the slave pty the bridge should open')
    ap.add_argument('--safety-pressed', action='store_true', help='start with power cut')
    ap.add_argument('--release-after', type=float, help='release the safety button after N s')
    ap.add_argument('--cord-pull-after', type=float, help='pull the start cord after N s')
    ap.add_argument('--fake-pose', action='store_true', help='publish a fake Lighthouse pose')
    args = ap.parse_args(argv)

    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    path = os.ttyname(slave)  # keep `slave` open so the master never sees EIO/hangup
    if os.path.lexists(args.link):
        os.remove(args.link)
    os.symlink(path, args.link)
    print(f'rp2040_sim listening on {path} (link {args.link})', flush=True)

    sim = Rp2040Sim(time.monotonic())
    if args.safety_pressed:
        sim.press_safety()
    if args.fake_pose:
        sim.set_pose(0.5, 1.0, 0.0, 0.9)
    start = time.monotonic()
    todo = []
    if args.release_after is not None:
        todo.append((args.release_after, sim.release_safety))
    if args.cord_pull_after is not None:
        todo.append((args.cord_pull_after, sim.pull_cord))
    try:
        while True:
            ready, _, _ = select.select([master], [], [], 0.005)
            if ready:
                try:
                    sim.feed(os.read(master, 4096))
                except OSError as exc:
                    if exc.errno not in (errno.EAGAIN, errno.EIO):
                        raise
            now = time.monotonic()
            for item in [t for t in todo if now - start >= t[0]]:
                todo.remove(item)
                item[1]()
            out = sim.tick(now)
            while out:
                try:
                    out = out[os.write(master, out):]
                except BlockingIOError:
                    break  # nobody reading: drop (USB would too)
                except OSError:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if os.path.islink(args.link):
            os.remove(args.link)


if __name__ == '__main__':
    main()
