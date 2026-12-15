import pytest

from rp2040_bridge import protocol as p
from rp2040_bridge.core import BridgeCore, BridgeSettings
from rp2040_bridge.simulator import Rp2040Sim

SETTINGS = BridgeSettings(pump_pins={1: (0, 0), 2: (0, 1)}, pwm_pulse_us={0: (500, 2500)})


class Link:
    """BridgeCore <-> Rp2040Sim over memory, advancing a shared clock."""

    def __init__(self, settings=SETTINGS, sim=None):
        self.sim = sim or Rp2040Sim()
        self.core = BridgeCore(settings, self.sim.feed)
        self.t = 0.0
        self.received = []

    def run(self, dt, step=0.01):
        end = self.t + dt
        while self.t < end:
            self.t += step
            self.core.tick(self.t)
            self.received += self.core.on_bytes(self.sim.tick(self.t), self.t)


def test_config_handshake():
    link = Link()
    link.run(0.2)
    assert link.core.config_ok and link.core.link_up(link.t)
    assert link.sim.config.hash() == SETTINGS.to_config().hash()
    assert link.core.power_on and link.core.cord_inserted
    assert link.core.status_rate() == pytest.approx(50, rel=0.15)
    assert link.core.clock.valid


def test_wrong_hash_causes_resend():
    link = Link()
    sent = []
    link.core._send = lambda b: (sent.append(b), link.sim.feed(b))
    link.run(0.1)
    n_cfg = sum(1 for b in sent for _, m in p.FrameDecoder().feed(b) if isinstance(m, p.Config))
    assert n_cfg == 1 and link.core.config_ok
    # firmware "reboots" with a stale config: hash no longer matches
    link.sim.config = p.Config(pumps=[(7, 0, 0)])
    link.run(1.2)
    n_cfg = sum(1 for b in sent for _, m in p.FrameDecoder().feed(b) if isinstance(m, p.Config))
    assert n_cfg == 2 and link.core.config_ok
    assert link.sim.config.hash() == SETTINGS.to_config().hash()


def test_pump_and_pwm_translation():
    link = Link()
    link.run(0.2)
    assert link.core.set_pump(1, True)
    assert not link.core.set_pump(9, True)
    assert link.core.set_pwm(0, True, 90.0)
    assert not link.core.set_pwm(4, True, 0.0)
    link.run(0.1)
    assert link.sim.pump_mask == 0b10
    assert link.sim.pwm_pulse == {0: 1500}
    assert link.core.pump_mask == 0b10
    link.core.set_pwm(0, True, 400.0)  # clamped
    link.run(0.05)
    assert link.sim.pwm_pulse == {0: 2500}
    link.core.set_pwm(0, False)
    link.core.set_pump(1, False)
    link.run(0.1)
    assert link.sim.pwm_pulse == {} and link.sim.pump_mask == 0


def test_power_state_reported():
    link = Link()
    link.run(0.1)
    link.sim.press_safety()
    link.run(0.1)
    assert not link.core.power_on
    link.sim.release_safety()
    link.run(0.1)
    assert link.core.power_on


def test_cord_gate_and_lockout():
    link = Link()
    link.run(0.2)
    link.sim.pull_cord()            # match not ready: ignored
    link.run(0.1)
    assert not link.core.pop_start_request()
    link.sim.insert_cord()
    link.core.set_match_state(True, False)
    link.run(0.1)
    link.sim.pull_cord()
    link.run(0.1)
    assert link.core.pop_start_request()
    assert not link.core.pop_start_request()
    link.sim.insert_cord()
    link.sim.pull_cord()            # within 1.5 s lockout
    link.run(0.1)
    assert not link.core.pop_start_request()
    link.run(1.6)
    link.sim.insert_cord()
    link.sim.pull_cord()
    link.run(0.1)
    assert link.core.pop_start_request()


def test_cord_ignored_when_match_active():
    link = Link()
    link.core.set_match_state(True, True)
    link.run(0.2)
    link.sim.pull_cord()
    link.run(0.1)
    assert not link.core.pop_start_request()


def test_link_loss_detection_and_recovery():
    link = Link()
    link.run(0.3)
    assert link.core.link_up(link.t)
    link.sim.link_up = False
    link.run(0.4)
    assert link.core.link_up(link.t)       # < 0.5 s
    link.run(0.3)
    assert not link.core.link_up(link.t)
    link.sim.link_up = True
    link.run(0.2)
    assert link.core.link_up(link.t)


def test_pose_gets_host_timestamp():
    link = Link()
    link.sim.set_pose(1.0, 2.0, 0.5, 0.9)
    link.run(0.3)
    assert link.core.pose.x == 1.0
    assert link.core.pose_host_s == pytest.approx(link.t, abs=0.1)


def test_crc_errors_counted():
    link = Link()
    link.run(0.1)
    link.core.on_bytes(b'garbage\x00', link.t)
    assert link.core.crc_errors == 1


def _match_msgs(link, n):
    """MatchStart/MatchReset messages the sim's decoder would have seen: sniff the core's output."""
    return [m for b in link.sent[n:] for _, m in p.FrameDecoder().feed(b)
            if isinstance(m, (p.MatchStart, p.MatchReset))]


def sniffing_link():
    link = Link()
    link.sent = []
    link.core._send = lambda b: (link.sent.append(b), link.sim.feed(b))
    return link


def test_match_start_and_reset_follow_phase():
    link = sniffing_link()
    link.run(0.2)
    link.core.set_phase('SETUP')
    link.run(0.05)
    assert _match_msgs(link, 0) == [p.MatchReset()]
    n = len(link.sent)
    link.core.set_match_time(12.0, link.t)
    link.core.set_phase('EARLY')
    link.core.set_phase('MID')      # no second start
    link.run(0.05)
    msgs = _match_msgs(link, n)
    assert len(msgs) == 1 and 12_000 <= msgs[0].elapsed_ms < 12_060
    assert link.sim.match_timer_running
    link.core.set_phase('SETUP')
    link.run(0.05)
    assert not link.sim.match_timer_running


def test_match_start_clamps_negative_time_and_resends_on_reconnect():
    link = sniffing_link()
    link.run(0.2)
    link.core.set_match_time(-1.0, link.t)
    link.core.set_phase('EARLY')
    link.run(0.05)
    assert _match_msgs(link, 0) == [p.MatchStart(0)]
    # firmware reboots: config hash gone, timer gone -> resent once config is back
    link.sim.config = None
    link.sim._deadline = None
    link.core.set_match_time(30.0, link.t)
    link.run(1.0)
    assert link.sim.match_timer_running
    assert len(_match_msgs(link, 0)) == 2
    link.core.set_phase('FINISHED')
    n = len(link.sent)
    link.sim.config = None
    link.run(1.0)
    assert _match_msgs(link, n) == []


def test_match_start_waits_for_config():
    link = sniffing_link()
    link.core.set_phase('EARLY')
    link.core.tick(0.0)
    assert _match_msgs(link, 0) == []   # config first
    link.run(0.2)
    assert link.sim.match_timer_running
