from rp2040_bridge import protocol as p
from rp2040_bridge.simulator import Rp2040Sim

CFG = p.Config(pumps=[(1, 0, 0), (2, 0, 1)], pwm=[(0, 500, 2500)], match_total_ms=100_000)


class Host:
    """Minimal host: sends frames, collects what the sim answers."""

    def __init__(self, sim):
        self.sim, self.seq, self.t = sim, 0, 0.0
        self.msgs = []
        self.dec = p.FrameDecoder()

    def send(self, msg):
        self.seq += 1
        self.sim.feed(p.encode_frame(msg, self.seq))
        return self.seq

    def run(self, dt):
        end = self.t + dt
        while self.t < end:
            self.t += 0.01
            self.msgs += [m for _, m in self.dec.feed(self.sim.tick(self.t))]

    def last(self, cls):
        return [m for m in self.msgs if isinstance(m, cls)][-1]

    def ack(self, msg):
        n = len(self.msgs)
        seq = self.send(msg)
        self.run(0.05)
        return next(m for m in self.msgs[n:] if isinstance(m, p.Ack) and m.acked_seq == seq)


def make():
    sim = Rp2040Sim()
    h = Host(sim)
    assert h.ack(CFG).ok
    return sim, h


def test_status_rate_and_hash():
    sim, h = make()
    h.msgs.clear()
    h.run(1.0)
    n = len([m for m in h.msgs if isinstance(m, p.Status)])
    assert 45 <= n <= 55
    assert h.last(p.Status).config_hash == CFG.hash()


def test_pump_on_off_and_pwm():
    sim, h = make()
    assert h.ack(p.PumpCmd(1, True)).ok
    assert h.ack(p.PwmCmd(0, 1500)).ok
    h.run(0.05)
    st = h.last(p.Status)
    assert st.pump_mask == 0b10 and st.pwm_on_mask == 1
    assert h.ack(p.PumpCmd(1, False)).ok and h.ack(p.PwmCmd(0, 0)).ok
    h.run(0.05)
    st = h.last(p.Status)
    assert st.pump_mask == 0 and st.pwm_on_mask == 0


def test_unknown_id_refused():
    sim, h = make()
    assert not h.ack(p.PumpCmd(9, True)).ok
    assert h.last(p.Log).text == 'pump 9: unknown id'
    assert not h.ack(p.PwmCmd(5, 1000)).ok


def test_power_cut_clears_refuses_and_release_does_not_reenergize():
    sim, h = make()
    h.ack(p.PumpCmd(1, True))
    h.ack(p.PwmCmd(0, 1500))
    sim.press_safety()
    h.run(0.05)
    st = h.last(p.Status)
    assert not st.power_on and st.pump_mask == 0 and st.pwm_on_mask == 0
    assert not h.ack(p.PumpCmd(1, True)).ok
    assert h.last(p.Log).text == 'pump 1: no power'
    assert not h.ack(p.PwmCmd(0, 1500)).ok
    sim.release_safety()
    h.run(0.1)
    st = h.last(p.Status)
    assert st.power_on and st.pump_mask == 0 and st.pwm_on_mask == 0
    kinds = [m.kind for m in h.msgs if isinstance(m, p.Event)]
    assert kinds == [p.EV_POWER_CUT, p.EV_POWER_RESTORED]


def test_link_loss_holds_outputs():
    sim, h = make()
    h.ack(p.PumpCmd(2, True))
    h.run(1.5)  # no heartbeat at all: > 0.5 s
    assert sim.heartbeat_lost
    assert h.last(p.Status).pump_mask == 0b100
    sim.link_up = False
    h.msgs.clear()
    h.run(1.0)
    assert h.msgs == [] and sim.pump_mask == 0b100


def test_cord_starts_match_timer_and_cuts_pumps_at_100s():
    sim, h = make()
    h.ack(p.PumpCmd(1, True))
    sim.pull_cord()
    h.run(0.05)
    assert h.last(p.Status).match_timer_running
    assert p.EV_CORD_PULLED in [m.kind for m in h.msgs if isinstance(m, p.Event)]
    h.run(99.0)
    assert h.last(p.Status).pump_mask == 0b10
    h.run(1.5)
    assert h.last(p.Status).pump_mask == 0
    ev = [m for m in h.msgs if isinstance(m, p.Event) and m.kind == p.EV_MATCH_PUMPS_OFF]
    assert len(ev) == 1 and ev[0].value == 0b10
    assert h.ack(p.PumpCmd(1, True)).ok  # no lock after the cut


def test_match_start_from_host_replaces_cord_timer_and_reset_clears_it():
    sim, h = make()
    h.ack(p.PumpCmd(1, True))
    sim.pull_cord()
    h.run(1.0)
    h.send(p.MatchStart(90_000))        # host: 90 s already elapsed -> 10 s left
    h.run(9.0)
    assert h.last(p.Status).pump_mask == 0b10
    h.run(1.5)
    assert h.last(p.Status).pump_mask == 0 and not h.last(p.Status).match_timer_running
    h.send(p.MatchStart(0))
    h.run(0.05)
    assert h.last(p.Status).match_timer_running
    h.send(p.MatchReset())
    h.run(0.05)
    assert not h.last(p.Status).match_timer_running


def test_bad_pwm_pulse_refused_and_pose():
    sim, h = make()
    assert not h.ack(p.PwmCmd(0, 100)).ok
    assert 'out of range' in h.last(p.Log).text
    sim.set_pose(1.0, 0.5, 0.2, 0.8)
    h.run(0.2)
    assert h.last(p.Pose).x == 1.0
