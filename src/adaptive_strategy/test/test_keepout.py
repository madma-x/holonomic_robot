import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'table_sim', 'test'))
import test_scoring as ts  # noqa: E402
from adaptive_strategy.keepout import dist_outside_polygon  # noqa: E402
from test_bans import brain  # noqa: E402


def test_dist():
    sq = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert dist_outside_polygon(0.5, 0.5, sq) == 0.0
    assert abs(dist_outside_polygon(1.3, 0.5, sq) - 0.3) < 1e-9


def test_steal_backout_length_clears_the_castle():
    """Back-out after a steal pick: along the dock axis, the centre ends >= steal_backout_clear_m outside the
    opponent castle polygon, for S_B3/S_B4/S_B5. Blue = the yellow case mirrored (x -> 3 - x), against the
    yellow castle polygon (the field's steal spots are only hand-tuned for the yellow team)."""
    import yaml
    from adaptive_strategy.planner_brain import PlannerBrain
    from test_bans import params
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    for team in ('yellow', 'blue'):
        b = PlannerBrain(w.field, team, params(), sim_cfg=sim)
        poly = [(float(x), float(y)) for x, y in w.field.keepout_poly(team)]
        steals = [s for s in w.field.stacks if s.label in ('S_B3', 'S_B4', 'S_B5')]
        assert len(steals) == 3
        for st in steals:
            sp = w.field.pick_spots(st, b.r_in)[0]
            x, y, ang = sp.x, sp.y, sp.face_heading
            if team == 'blue':
                x, ang = w.field.length - x, math.pi - ang
            L = b._steal_backout_len(x, y, ang)
            ex, ey = x - L * math.cos(ang), y - L * math.sin(ang)
            assert 0.0 < L <= b.steal_backout_max + 1e-9, (team, st.label, L)
            assert dist_outside_polygon(ex, ey, poly) >= b.steal_backout_clear - 1e-6, (team, st.label, L)
            assert 0.0 < ex < w.field.length and 0.0 < ey < w.field.width
