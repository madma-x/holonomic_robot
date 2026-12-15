"""Link logic between the host and the RP2040 (no ROS imports).

The core never touches a serial port or a clock: bytes go in through
`on_bytes(data, now)`, out through the `send` callback, and `now` is any
monotonic time in seconds. This makes it testable against `Rp2040Sim`.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Optional

from . import protocol as p
from .clock_sync import ClockSync

CONFIG_RESEND_S = 0.5
RATE_WINDOW_S = 2.0
IDLE_PHASES = ('SETUP', 'FINISHED')  # every other /game/phase value = match running


@dataclass
class BridgeSettings:
    """Everything configurable, usually loaded from bridge.yaml + actuators.yaml."""
    pump_pins: dict[int, tuple[int, int]] = field(default_factory=dict)       # id -> (port, pin)
    pwm_pulse_us: dict[int, tuple[int, int]] = field(default_factory=dict)    # ch -> (min, max)
    cord_pin: int = 28
    cord_pulled_level: int = 1
    cord_debounce_ms: int = 50
    start_lockout_s: float = 1.5
    match_total_s: float = 100.0
    heartbeat_s: float = 0.1
    link_timeout_s: float = 0.5

    def to_config(self) -> p.Config:
        return p.Config(
            pumps=[(i, *pp) for i, pp in sorted(self.pump_pins.items())],
            pwm=[(c, *lim) for c, lim in sorted(self.pwm_pulse_us.items())],
            cord_pin=self.cord_pin, cord_pulled_level=self.cord_pulled_level,
            cord_debounce_ms=self.cord_debounce_ms,
            match_total_ms=int(round(self.match_total_s * 1000)))


class BridgeCore:
    """Config handshake, heartbeat, command translation, cord gate, link state."""

    def __init__(self, settings: BridgeSettings, send: Callable[[bytes], None]) -> None:
        self.settings = settings
        self._send = send
        self._config = settings.to_config()
        self._config_hash = self._config.hash()
        self._decoder = p.FrameDecoder()
        self.clock = ClockSync()
        self._seq = 0
        self._last_config_t = -1e9
        self._last_hb_t = -1e9
        self._last_status_t: Optional[float] = None
        self._status_times: deque[float] = deque()
        self._last_start_t = -1e9
        self._start_pending = False
        self.match_ready = False
        self.match_active = False
        self._phase: Optional[str] = None
        self._match_time = (-1.0, 0.0)   # (/game/match_time value, host time received)
        self._match_sent = True          # False = MATCH_START still to be delivered
        self.status: Optional[p.Status] = None
        self.pose: Optional[p.Pose] = None
        self.pose_host_s: Optional[float] = None
        self.rx_frames = 0

    # -------------------------------------------------------------- state --

    def reset_link(self) -> None:
        """Call after (re)opening the port: forget the old link state."""
        self._decoder = p.FrameDecoder()
        self._last_status_t = None
        self._status_times.clear()
        self.status = None
        self._last_config_t = -1e9

    def link_up(self, now: float) -> bool:
        """True while STATUS packets keep arriving."""
        return (self._last_status_t is not None
                and now - self._last_status_t <= self.settings.link_timeout_s)

    def status_age(self, now: float) -> Optional[float]:
        """Seconds since the last STATUS (None if never received)."""
        return None if self._last_status_t is None else round(now - self._last_status_t, 3)

    @property
    def config_ok(self) -> bool:
        return self.status is not None and self.status.config_hash == self._config_hash

    @property
    def power_on(self) -> bool:
        return self.status is not None and self.status.power_on

    @property
    def cord_inserted(self) -> bool:
        return self.status is not None and self.status.cord_inserted

    @property
    def pump_mask(self) -> int:
        return self.status.pump_mask if self.status else 0

    @property
    def crc_errors(self) -> int:
        return self._decoder.crc_errors

    def status_rate(self) -> float:
        """STATUS packets per second over the last couple of seconds."""
        if len(self._status_times) < 2:
            return 0.0
        return (len(self._status_times) - 1) / max(
            self._status_times[-1] - self._status_times[0], 1e-6)

    # ----------------------------------------------------------- outgoing --

    def _tx(self, msg: p.Message) -> None:
        self._send(p.encode_frame(msg, self._seq))
        self._seq = (self._seq + 1) & 0xFF

    def tick(self, now: float) -> None:
        """Periodic work: config (re)send until the hash matches, heartbeat."""
        if not self.config_ok and now - self._last_config_t >= CONFIG_RESEND_S:
            self._last_config_t = now
            self._tx(self._config)
        if self._match_running():
            if not self.config_ok:
                self._match_sent = False  # reconnect/reboot: the firmware timer is gone
            elif not self._match_sent:
                self._match_sent = True
                elapsed, t_rx = self._match_time
                self._tx(p.MatchStart(int((elapsed + now - t_rx) * 1000) if elapsed >= 0 else 0))
        if now - self._last_hb_t >= self.settings.heartbeat_s:
            self._last_hb_t = now
            self._tx(p.Heartbeat())

    def set_pump(self, pump_id: int, on: bool) -> bool:
        """Send a pump command; False if the pump is not configured."""
        if pump_id not in self.settings.pump_pins:
            return False
        self._tx(p.PumpCmd(pump_id, on))
        return True

    def set_pwm(self, channel: int, enable: bool, deg: float = 0.0) -> bool:
        """Send a PWM command (deg -> pulse with the channel limits); False if unknown."""
        limits = self.settings.pwm_pulse_us.get(channel)
        if limits is None:
            return False
        lo, hi = limits
        deg = min(180.0, max(0.0, deg))
        self._tx(p.PwmCmd(channel, int(round(lo + (hi - lo) * deg / 180.0)) if enable else 0))
        return True

    def _match_running(self) -> bool:
        return self._phase not in (None, *IDLE_PHASES)

    def set_match_time(self, seconds: float, now: float) -> None:
        """Latest /game/match_time (seconds since match start, -1 before)."""
        self._match_time = (seconds, now)

    def set_phase(self, phase: str) -> None:
        """Latest /game/phase. The host is the authority for the firmware match timer:
        MATCH_START (sent from tick() once the config is in) when a match starts,
        MATCH_RESET at SETUP."""
        old, self._phase = self._phase, phase
        if phase == old:
            return
        if phase == 'SETUP':
            self._match_sent = True
            self._tx(p.MatchReset())
        elif old in (None, *IDLE_PHASES):
            self._match_sent = False  # a match just started (or we joined mid-match)

    def set_match_state(self, ready: bool, active: bool) -> None:
        self.match_ready, self.match_active = ready, active

    # ----------------------------------------------------------- incoming --

    def on_bytes(self, data: bytes, now: float) -> list[p.Message]:
        """Feed received bytes; returns the Event/Log/Pose/Ack messages for the caller."""
        passthrough: list[p.Message] = []
        for _, msg in self._decoder.feed(data):
            self.rx_frames += 1
            if isinstance(msg, p.Status):
                self.status = msg
                self._last_status_t = now
                self.clock.update(msg.uptime_us, now)
                self._status_times.append(now)
                while now - self._status_times[0] > RATE_WINDOW_S:
                    self._status_times.popleft()
            elif isinstance(msg, p.Pose):
                self.pose = msg
                self.pose_host_s = self.clock.to_host(msg.uptime_us)
                passthrough.append(msg)
            elif isinstance(msg, p.Event):
                if msg.kind == p.EV_CORD_PULLED:
                    self._on_cord_pulled(now)
                passthrough.append(msg)
            elif isinstance(msg, (p.Log, p.Ack)):
                passthrough.append(msg)
        return passthrough

    def _on_cord_pulled(self, now: float) -> None:
        if now - self._last_start_t < self.settings.start_lockout_s:
            return
        if not (self.match_ready and not self.match_active):
            return
        self._last_start_t = now
        self._start_pending = True

    def pop_start_request(self) -> bool:
        """True once per accepted cord pull: the caller must start the match now."""
        pending, self._start_pending = self._start_pending, False
        return pending


def load_settings(bridge_yaml: str, actuators_yaml: str) -> BridgeSettings:
    """Build settings: ids/channels from actuators.yaml, pins/pulses from bridge.yaml."""
    import yaml
    with open(bridge_yaml) as f:
        cfg = yaml.safe_load(f) or {}
    with open(actuators_yaml) as f:
        actuators = (yaml.safe_load(f) or {}).get('actuators', {})
    pump_ids = {int(a['id']) for a in actuators.values() if a.get('driver') == 'pump'}
    channels = {int(a['id']) for a in actuators.values() if a.get('driver') == 'pwm'}
    pins = {int(k): (int(v[0]), int(v[1])) for k, v in cfg.get('pump_pins', {}).items()}
    pulses = {int(k): (int(v[0]), int(v[1])) for k, v in cfg.get('pwm_pulse_us', {}).items()}
    missing = (pump_ids - pins.keys()) | (channels - pulses.keys())
    if missing:
        raise ValueError(f'bridge.yaml has no pin/pulse entry for ids {sorted(missing)}')
    return BridgeSettings(
        pump_pins={i: pins[i] for i in sorted(pump_ids)},
        pwm_pulse_us={c: pulses[c] for c in sorted(channels)},
        cord_pin=int(cfg.get('cord_pin', 28)),
        cord_pulled_level=int(cfg.get('cord_pulled_level', 1)),
        cord_debounce_ms=int(cfg.get('cord_debounce_ms', 50)),
        start_lockout_s=float(cfg.get('start_lockout_s', 1.5)),
        match_total_s=float(cfg.get('match_total_s', 100.0)),
        heartbeat_s=float(cfg.get('heartbeat_s', 0.1)),
        link_timeout_s=float(cfg.get('link_timeout_s', 0.5)))
