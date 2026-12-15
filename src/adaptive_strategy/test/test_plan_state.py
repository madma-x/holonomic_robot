"""PlanState simulator vs World: same legality, same scoring.

Run: PYTHONPATH=src/table_sim:src/adaptive_strategy python3 src/adaptive_strategy/test/test_plan_state.py
"""
import copy
import os
import random
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'table_sim', 'test'))
import test_scoring as ts  # noqa: E402
from dataclasses import replace as ps_replace  # noqa: E402

from adaptive_strategy.plan_state import WALL, PlanModel, apply, legal_actions, points  # noqa: E402

DOCKS = os.path.join(HERE, '..', 'config', 'dock_poses.json')


def make():
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    return w, PlanModel(w.field, sim, 'yellow', DOCKS)


def world_pick(w, m, si, f, n):
    r = w.robots['us']
    assert r.faces[f] == 0, 'model must only pick onto empty faces'
    zr = m.regrip.get(si)
    if zr is not None:                       # repick of our own horizontal pile (mirrors World's pick)
        zn = m.zones[zr].name
        w.zones[zn] -= n
        if w.zones[zn] < w.field.zone_capacity:
            w.zone_kind[zn] = None
        r.faces[f] += n
        return
    w.stacks[m.stacks[si].name] -= n
    r.faces[f] += n


def world_flip(w, f):
    r = w.robots['us']
    r.vertical[f] = not r.vertical[f]
    r.vertical_slots[f] = [r.vertical[f] and i < r.faces[f] for i in range(3)]


def world_drop(w, m, zi, f):
    """True if World accepts the drop (mutates w)."""
    r = w.robots['us']
    res = ts.drop_raw(w, m.zones[zi].name, f)
    return res.success


def compare(w, m, s):
    r = w.robots['us']
    assert tuple(r.faces) == s.faces, (r.faces, s.faces)
    assert tuple(r.vertical) == s.vert
    assert tuple(w.zones[z.name] for z in m.zones) == s.zbox
    assert tuple(w.zone_vertical[z.name] for z in m.zones) == s.zvert
    kinds = {None: 0, 'wall': 1, 'tower': 2, 'door': 3}
    assert tuple(kinds[w.zone_kind[z.name]] for z in m.zones) == s.zkind
    assert r.door_used == s.door_used
    park = w.field.scoring['robot_in_end_zone'] if w.score('yellow')['end_zone'] == 'full' else 0
    assert w.score('yellow')['total'] - park == points(m, s, include_park=False)


def test_random_walks(n_walks=40, depth=14, seed=1):
    rng = random.Random(seed)
    checked = 0
    for _ in range(n_walks):
        w, m = make()
        s = m.initial_state()
        for _ in range(depth):
            # legality: every drop candidate must agree with World
            for zi in range(len(m.zones)):
                for f in range(m.n_faces):
                    ok_a = apply(m, s, ('drop', zi, f), check_home=False) is not None
                    if s.flip_debt:
                        continue        # model-only rule (flip completed on the way in), World has no equivalent
                    ok_w = world_drop(copy.deepcopy(w), m, zi, f) if s.faces[f] else False
                    assert ok_a == ok_w, ('drop', m.zone_label[zi], f, s, ok_a, ok_w)
                    checked += 1
            moves = [(a, ns) for a, ns in legal_actions(m, s) if a[0] != 'home']
            if not moves:
                break
            a, ns = rng.choice(moves)
            if a[0] == 'pick':
                world_pick(w, m, a[1], a[2], ns.faces[a[2]])
            elif a[0] == 'flip':
                world_flip(w, a[1])
            elif a[0] == 'regrip':
                r = w.robots['us']
                r.faces[m.flip_face], r.faces[a[1]] = r.faces[a[1]], 0
            else:
                assert world_drop(w, m, a[1], a[2])
            s = ns
            compare(w, m, s)
    print(f'random walks ok ({checked} drop legality checks)')


def test_scripted_scores():
    w, m = make()
    s = m.initial_state()
    z = {l: i for i, l in enumerate(m.zone_label)}
    seq = [('pick', 1, 0), ('pick', 0, 2), ('drop', z['Y1'], 2)]   # face 2 docked at Y1: face 0 can flip there
    for a in seq:
        s = apply(m, s, a, check_home=False)
        assert s, a
    assert points(m, s, False) == 8
    # door on the flip face: flip, 2 posts, un-flip the last box, lid
    for a in [('flip', 0), ('drop', z['Y3'], 0), ('flip', 0), ('drop', z['Y3'], 0)]:
        s = apply(m, s, a, check_home=False)
        assert s, a
    assert points(m, s, False) == 8 + 23 and s.door_used
    print('scripted ok')


def test_timing():
    w, m = make()
    t0 = time.time()
    s = m.initial_state()
    n = 0
    for _ in range(200):
        for a, ns in legal_actions(m, s):
            n += 1
    dt = time.time() - t0
    print(f'{n} transitions in {dt*1000:.0f} ms (incl. travel-matrix warmup); nodes={len(m.travel.nodes)}')
    t0 = time.time()
    for _ in range(200):
        legal_actions(m, s)
    print(f'legal_actions (warm): {(time.time()-t0)/200*1e6:.0f} us/call')


def test_short_flip_face_load_guard():
    """Short flat load on face 0 (Max 2026-12-15): a wall of 1-2 boxes in a non-door rect zone is fine; the
    door zone only once the door is out of reach."""
    from adaptive_strategy.planner_brain import PlannerBrain
    from adaptive_strategy.planner import DOOR_MIN_TIME
    import yaml
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    from table_sim import headless
    params = headless.load_params(os.path.join(HERE, '..', 'config', 'strategy.yaml'))
    b = PlannerBrain(w.field, 'yellow', params, sim_cfg=sim)
    m = b.model
    assert 'short_pile_late_s' not in params
    zi = {m.zone_label[i]: i for i in range(len(m.zones))}
    ff = m.flip_face
    faces = tuple(2 if f == ff else 0 for f in range(m.n_faces))
    s0 = m.initial_state()
    zb, zk = list(s0.zbox), list(s0.zkind)
    for z in ('Y1', 'Y3'):                      # Y1 -> Y3 built: then every other wall is free to drop
        zb[zi[z]], zk[zi[z]] = 3, WALL
    s = ps_replace(s0, t=30.0, faces=faces, node='start', zbox=tuple(zb), zkind=tuple(zk),
                   dropped=(zi['Y1'], zi['Y3']))
    assert any(c >= m.capacity for c in s.stacks)
    # wall of 2 in a free non-door rect zone: allowed, even with a stack of 3 left and boxes on another face
    assert b.guard(s, ('drop', zi['Y2'], ff)) is not False
    s_oth = ps_replace(s, faces=_set_tuple(faces, (ff + 1) % m.n_faces, 3))
    assert b.guard(s_oth, ('drop', zi['Y2'], ff)) is not False
    # door zone: refused while the door is possible (a stack of 3 left, time left)
    assert not b.guard(s, ('drop', zi['Y5'], ff))
    # allowed once it is not: no stack of 3 ...
    s_nostack = ps_replace(s, stacks=tuple(0 for _ in s.stacks))
    assert b.guard(s_nostack, ('drop', zi['Y5'], ff)) is not False
    # ... or no time (<= DOOR_MIN_TIME left) ...
    s_late = ps_replace(s, t=m.duration - DOOR_MIN_TIME + 1.0)
    assert b.guard(s_late, ('drop', zi['Y5'], ff)) is not False
    # ... or the door was already built
    assert b.guard(ps_replace(s, door_used=True), ('drop', zi['Y5'], ff)) is not False


def test_standing_leftover_guard_and_yc2_closes_y3():
    """2026-12-15 match: a standing leftover box went into the door zone Y5 while the door was possible,
    and YC2 was refused (Y3 never built) so it was not a tower. Door zone reserved for any short flip-face
    load; YC2 needs no Y3 first, but Y3 is closed once YC2 holds a box."""
    from adaptive_strategy.planner_brain import PlannerBrain
    from adaptive_strategy.planner import DOOR_MIN_TIME
    from table_sim import headless
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    params = headless.load_params(os.path.join(HERE, '..', 'config', 'strategy.yaml'))
    b = PlannerBrain(w.field, 'yellow', params, sim_cfg=sim)
    m = b.model
    zi = {m.zone_label[i]: i for i in range(len(m.zones))}
    ff = m.flip_face
    s0 = m.initial_state()
    faces = tuple(1 if f == ff else 0 for f in range(m.n_faces))
    vert = tuple(f == ff for f in range(m.n_faces))
    zb, zk = list(s0.zbox), list(s0.zkind)
    for z in ('Y2', 'Y4'):
        zb[zi[z]], zk[zi[z]] = 3, WALL
    s = ps_replace(s0, t=40.0, faces=faces, vert=vert, node='start', zbox=tuple(zb), zkind=tuple(zk),
                   dropped=(zi['Y2'], zi['Y4']))
    assert any(c >= m.capacity for c in s.stacks)
    assert not b.guard(s, ('drop', zi['Y5'], ff))                       # standing box, door possible: refused
    assert b.guard(ps_replace(s, stacks=tuple(0 for _ in s.stacks)), ('drop', zi['Y5'], ff)) is not False
    assert b.guard(ps_replace(s, t=m.duration - DOOR_MIN_TIME + 1.0), ('drop', zi['Y5'], ff)) is not False
    # YC2 / YC3 only once Y1 and Y3 are built (Max, 2026-12-15; the 'closes: Y3' relaxation is reverted)
    lab = {st.label: i for i, st in enumerate(m.stacks)}
    zb[zi['YC4']] = 1
    sc = ps_replace(s, zbox=tuple(zb), dropped=s.dropped + (zi['YC4'],), picked=(lab['P2'],),
                    tsrc=lab['P2'], tlast=zi['YC4'])
    assert b.guard(sc, ('drop', zi['YC3'], ff)) is False                # Y1, Y3 not built: refused
    for z in ('Y1', 'Y3'):
        zb[zi[z]] = 3
    ok = ps_replace(sc, zbox=tuple(zb), dropped=sc.dropped + (zi['Y1'], zi['Y3']))
    assert b.guard(ok, ('drop', zi['YC3'], ff)) is not False            # Y1 + Y3 built: allowed
    late = ps_replace(sc, t=m.duration - 20.0)                           # 20 s < 2 walls x 12 s: no time for them
    assert b.guard(late, ('drop', zi['YC3'], ff)) is not False          # waived


def test_potential_counts_only_unlockable_circles():
    from adaptive_strategy import planner as pl
    _params, m, g = _planner_setup()          # builds the guard: stores the unlock rules on the model
    zi = {m.zone_label[i]: i for i in range(len(m.zones))}
    lab = {st.label: i for i, st in enumerate(m.stacks)}
    s0 = m.initial_state()
    zb, zk = list(s0.zbox), list(s0.zkind)
    for z in ('Y2', 'Y4'):
        zb[zi[z]], zk[zi[z]] = 3, WALL
    base = ps_replace(s0, t=20.0, zbox=tuple(zb), zkind=tuple(zk), dropped=(zi['Y2'], zi['Y4']))
    gone = ps_replace(base, stacks=tuple(0 if i == lab['P2'] else c for i, c in enumerate(base.stacks)))
    picked = ps_replace(gone, picked=(lab['P2'],))
    sc = m.scoring
    w = pl.POT_TOWER_W * (sc.get('box_in_zone', 0) + sc.get('tower_bonus', 0))
    p_ok, p_gone, p_picked = (pl._potential(m, s, 2.0, 4.0) for s in (base, gone, picked))
    assert abs((p_ok - p_gone) - w) < 1e-6, (p_ok, p_gone)       # P2 emptied by the opponent: no YC4
    assert abs(p_picked - p_ok) < 1e-6, (p_picked, p_ok)          # picked by us: YC4 counts again
    # not enough time for the drops YC1 still needs (Y1, Y3, P1 pick): not counted
    late = ps_replace(base, t=m.duration - 12.0)
    assert pl._potential(m, late, 2.0, 4.0) < p_ok - w


def _set_tuple(t, i, v):
    return tuple(v if j == i else x for j, x in enumerate(t))


if __name__ == '__main__':
    test_scripted_scores()
    test_random_walks()
    test_timing()


def test_rules_guard():
    from adaptive_strategy.rules import build_guard
    from table_sim import headless
    params = headless.load_params(os.path.join(HERE, '..', 'config', 'strategy.yaml'))
    w, m = make()
    g = build_guard(m, params['drop_rules'])
    z = {l: i for i, l in enumerate(m.zone_label)}
    s = m.initial_state()
    lab = {st.label: i for i, st in enumerate(m.stacks)}
    # P1/P2 feed towers: only onto the flip face
    assert apply(m, s, ('pick', lab['P1'], 1), g) is None and apply(m, s, ('pick', lab['P2'], 2), g) is None
    assert apply(m, s, ('pick', lab['P1'], m.flip_face), g) is not None
    for a in [('pick', lab['P5'], 1), ('pick', lab['P6'], 2), ('pick', lab['P7'], 0)]:
        s = apply(m, s, a, g)
    # the match's first drop must be Y1 or Y2
    for bad in ('Y3', 'Y4', 'Y5', 'YC2'):
        assert apply(m, s, ('drop', z[bad], 0), g) is None, bad
    assert apply(m, s, ('drop', z['Y2'], 1), g) is not None
    # door posts only at Y5 (lid needs an in-castle un-flip); Y5 door may finish after 'last'
    from dataclasses import replace
    v = replace(m.initial_state(), faces=(3, 0, 0), vert=(True, False, False), dropped=(z['Y1'], z['Y3']))
    assert apply(m, v, ('drop', z['Y2'], 0), g) is None and apply(m, v, ('drop', z['Y4'], 0), g) is None
    d1 = apply(m, v, ('drop', z['Y5'], 0), g)
    assert d1 is not None and d1.door_zone == z['Y5']
    d2 = apply(m, d1, ('flip', 0), g)
    assert d2 is not None and apply(m, d2, ('drop', z['Y5'], 0), g).door_used
    # YC2 needs P1 picked, whatever has been dropped
    from dataclasses import replace as _r
    p1 = next(i for i, st in enumerate(m.stacks) if st.label == 'P1')
    base = _r(m.initial_state(), faces=(3, 0, 0), vert=(True, False, False), dropped=(z['Y1'], z['Y3']))
    assert apply(m, base, ('drop', z['YC2'], 0), g) is None
    assert apply(m, _r(base, picked=(p1,)), ('drop', z['YC2'], 0), g) is not None
    # Y3 needs Y1 dropped before, Y4 needs Y2 (not just a first-drop rule)
    s2 = apply(m, s, ('drop', z['Y2'], 1), g)
    assert s2 is not None and apply(m, s2, ('drop', z['Y3'], 2), g) is None
    # YC1 needs Y1+Y3 dropped and P1 picked
    assert apply(m, s, ('drop', z['YC1'], 0), g) is None
    s = apply(m, s, ('drop', z['Y1'], 1), g)
    assert s
    # Y1 first -> only Y3 (or a flip, or abandoning home) may follow; no pick, no other drop
    kinds = {(a[0], a[1] if a[0] == 'drop' else None) for a, _ in legal_actions(m, s, g)}
    assert kinds <= {('drop', z['Y3']), ('flip', None), ('home', None)}, kinds   # home = abandon
    s = apply(m, s, ('drop', z['Y3'], 2), g)
    assert s and any(a[0] == 'pick' for a, _ in legal_actions(m, s, g))
    # Y5 only with just its own face loaded
    g2 = build_guard(m, [r for r in params['drop_rules'] if r.get('zone') == 'Y5'])   # Y5 rule only
    t = m.initial_state()
    t = apply(m, t, ('pick', 0, 1), g2); t = apply(m, t, ('pick', 1, 2), g2)
    assert apply(m, t, ('drop', z['Y5'], 1), g2) is None
    t2 = apply(m, m.initial_state(), ('pick', 0, 1), g2)
    assert apply(m, t2, ('drop', z['Y5'], 1), g2) is not None
    print('rules guard ok')


if __name__ == '__main__':
    test_rules_guard()


def test_scenarios():
    from adaptive_strategy.scenarios import ScenarioSet
    from adaptive_strategy.planner import plan_robust, simulate_open_loop
    w, m = make()
    sc = ScenarioSet(w.field, 'yellow')
    assert abs(sum(s.prob for s in sc.scenarios) - 1) < 1e-9
    # aggressive opponent empties OUR centre/near stacks before the defensive one
    ag = next(s for s in sc.scenarios if s.name == 'aggressive')
    de = next(s for s in sc.scenarios if s.name == 'defensive')
    ours = [i for i, st in enumerate(w.field.stacks) if st.side == 'yellow']
    assert min(ag.take[i] for i in ours) < min(de.take[i] for i in ours)
    # sighting near the aggressive path shifts weight to it
    x, y = ag.pos_at(10.0)
    before = {s.name: s.prob for s in sc.scenarios}
    sc.observe_position(10.0, x, y, 0.05)
    assert next(s.prob for s in sc.scenarios if s.name == 'aggressive') > before['aggressive']
    m.scen = sc
    acts, info = plan_robust(m, m.initial_state(), None, sc, 40.0, beam=60, depth=10)
    assert acts and 'p_ok' in info
    print('scenarios ok', {k: round(v, 2) for k, v in info.items() if isinstance(v, float)})


def test_scenario_updates():
    from adaptive_strategy.scenarios import ScenarioSet
    w, m = make()
    sc = ScenarioSet(w.field, 'yellow')
    names = {s.name for s in sc.scenarios}
    assert 'blocker' in names and abs(sum(s.prob for s in sc.scenarios) - 1) < 1e-9
    bl = next(s for s in sc.scenarios if s.name == 'blocker')
    assert all(t == float('inf') for t in bl.take)
    # one sighting is tempered: it must not flip the belief (old behaviour went 0.20 -> 0.61)
    ag = next(s for s in sc.scenarios if s.name == 'aggressive')
    x, y = ag.pos_at(10.0)
    sc.observe_position(10.0, x, y, 0.05)
    assert max(s.prob for s in sc.scenarios) < 0.6, sc.as_dict()
    # a stack seen still full at t=30 discredits scenarios that emptied it at 2.5 s
    p10 = next(i for i, st in enumerate(w.field.stacks) if st.label == 'P10')
    de = next(s for s in sc.scenarios if s.name == 'defensive')
    before = de.prob
    sc.observe_present(p10, 30.0)
    assert de.prob < before
    # denial now separates stacks (it used to be ~0.95 for almost all of them)
    m.scen = sc
    from adaptive_strategy.plan_state import _denial
    d = [_denial(m, i, 2.0) for i in range(len(w.field.stacks))]
    assert max(d) > 0.3 and min(d) < 0.5 * max(d) and len({round(x, 1) for x in d}) >= 4, d
    print('scenario updates ok')


def test_first_action_candidates_and_hysteresis():
    from adaptive_strategy.scenarios import ScenarioSet
    from adaptive_strategy.planner import plan, plan_robust
    w, m = make()
    sc = ScenarioSet(w.field, 'yellow'); m.scen = sc
    cands = []
    plan(m, m.initial_state(), None, 60, 8, collect=cands)
    firsts = {tuple(c[1][0]) for c in cands}
    assert len(firsts) >= 6, firsts          # many different first actions reach the re-ranking
    acts, info = plan_robust(m, m.initial_state(), None, sc, 40.0, beam=60, depth=8)
    # the previous best plan, offered back, keeps winning unless something clearly beats it
    acts2, info2 = plan_robust(m, m.initial_state(), None, sc, 40.0, beam=60, depth=8, incumbent=acts[1:] if False else acts)
    assert info2['kept_incumbent'] or info2['e_pts'] > info['e_pts']
    print('first-action candidates + hysteresis ok', len(firsts))


def test_keepout_and_early_risk():
    w, m = make()
    ko = w.field.keepout_poly('yellow')
    area = 0.5 * sum(ko[i][0] * ko[(i + 1) % len(ko)][1] - ko[(i + 1) % len(ko)][0] * ko[i][1] for i in range(len(ko)))
    assert area > 0 and ko[:, 0].min() > 1.9          # the mirrored (blue) castle, made CCW
    pl = m.travel.planner
    occ = pl.occupancy()
    assert occ[pl.cell((2.6, 1.0))] and not occ[pl.cell((1.0, 1.0))]   # inside the keep-out vs free table
    # our robot entering the opponent castle is counted as a fault, once per entry
    r = w.robots['us']
    r.x, r.y = 2.6, 1.45                               # in the blue castle, outside blue's start zone
    w._steal_zone = {}                                 # (no 'going to steal' exemption for this timing check)
    w.match_t0, w.time = 0.0, 5.0
    w._check_keepout()
    assert w.castle_faults == 0                        # allowed before 20 s
    w.time = 25.0
    w._check_keepout(); w._check_keepout()
    assert w.castle_faults == 1
    r.x, r.y = 1.0, 1.0
    w._check_keepout(); r.x, r.y = 2.6, 1.45; w._check_keepout()
    assert w.castle_faults == 2
    # the opponent's start zone is forbidden at ALL times; our own never is
    w2, m2 = make()
    r2 = w2.robots['us']
    w2.match_t0, w2.time = 0.0, 2.0
    r2.x, r2.y = 0.25, 1.0                             # our (yellow) start zone
    w2._check_keepout()
    assert w2.castle_faults == 0
    r2.x, r2.y = 2.75, 1.0                             # blue's start zone, at 2 s
    w2._check_keepout(); w2._check_keepout()
    assert w2.castle_faults == 1
    occ2 = m2.travel.planner.occupancy()
    assert occ2[m2.travel.planner.cell((2.75, 1.0))] and not occ2[m2.travel.planner.cell((0.25, 1.0))]
    assert m2.travel.planner_free.occupancy()[m2.travel.planner_free.cell((2.75, 1.0))]   # even when stealing
    near = [st.label for i, st in enumerate(m.stacks) if m.near_opp_castle(i)]
    assert near == ['P9', 'P10'], near
    p9 = next(i for i, st in enumerate(m.stacks) if st.label == 'P9')
    p5 = next(i for i, st in enumerate(m.stacks) if st.label == 'P5')
    assert m.castle_risk(p9, 3) < 0 < m.castle_risk(p9, 50) and m.castle_risk(p5, 3) == 0
    print('keep-out + early risk ok')


def test_regrip_model():
    """('regrip', f): moves face f's horizontal stack onto the empty flip face, only with room around."""
    w, m = make()
    s0 = m.initial_state()
    p5 = next(i for i, st in enumerate(m.stacks) if st.label == 'P5')
    s = ps_replace(s0, node='cur', faces=(0, 3, 0), stacks=tuple(0 if i == p5 else c for i, c in enumerate(s0.stacks)))
    m.travel.set_node('cur', (1.5, 1.0))                 # table centre: free
    ns = apply(m, s, ('regrip', 1))
    assert ns is not None and ns.faces == (3, 0, 0) and ns.node == 'cur' and ns.t > s.t
    assert ns.risk_cost == s.risk_cost + m.regrip_risk
    assert apply(m, s, ('regrip', 0)) is None                                   # the flip face itself
    assert apply(m, ps_replace(s, faces=(1, 3, 0)), ('regrip', 1)) is None      # flip face not empty
    assert apply(m, ps_replace(s, vert=(False, True, False)), ('regrip', 1)) is None   # vertical stack
    m.travel.set_node('cur', (1.32, 1.5))                # P5's pick pose: free once P5 is empty...
    assert apply(m, s, ('regrip', 1)) is not None
    assert apply(m, ps_replace(s, stacks=s0.stacks), ('regrip', 1)) is None    # ...blocked while it has boxes
    for xy in ((0.25, 1.0), (0.2, 0.5), (2.75, 1.0)):    # castles / walls
        m.travel.set_node('cur', xy)
        assert apply(m, s, ('regrip', 1)) is None, xy
    print('regrip model ok')


def test_regrip_world():
    """World: DROP_FLOOR leaves a floor pile, which another face picks back up."""
    import math
    from table_sim.world import DROP_FLOOR, PICK
    w, m = make()
    r = w.robots['us']
    w.match_t0, w.time = 0.0, 1.0
    r.x, r.y, r.th = 1.5, 1.0, 0.0
    r.faces = [0, 3, 0]
    assert w.request_action('us', 1, DROP_FLOOR)[0]
    w.time += 1.0
    w._update_action(r)
    assert r.faces == [0, 0, 0] and len(w.floor_piles) == 1
    (px, py, pth, n), = w.floor_piles.values()
    assert n == 3 and w.score('yellow')['boxes'] == 0
    # face 0 square to the pile's long side, on the robot's side
    a = math.atan2(r.y - py, r.x - px)
    appr = min((pth + math.pi / 2, pth - math.pi / 2), key=lambda v: abs(math.remainder(v - a, 2 * math.pi)))
    d = m.r_in + w.field.box_width / 2 + 0.01
    r.x, r.y, r.th = px + d * math.cos(appr), py + d * math.sin(appr), appr + math.pi
    assert w.request_action('us', 0, PICK)[0]
    for _ in range(2):
        w.time += 1.0
        w._update_action(r)
    assert r.faces == [3, 0, 0] and not w.floor_piles, (r.faces, w.floor_piles)
    print('regrip world ok')


if __name__ == '__main__':
    test_regrip_model()
    test_regrip_world()
    test_keepout_and_early_risk()
    test_scenarios()
    test_scenario_updates()
    test_first_action_candidates_and_hysteresis()


def _tower_state(m, t, faces=(3, 0, 0)):
    """Y1-Y4 built, P1 + P2 picked (YC1 and YC4 rules met), flip face holds a standing stack, 4 circles free."""
    from adaptive_strategy.plan_state import WALL
    z = {l: i for i, l in enumerate(m.zone_label)}
    lab = {st.label: i for i, st in enumerate(m.stacks)}
    walls = ('Y1', 'Y2', 'Y3', 'Y4')
    return ps_replace(m.initial_state(), t=t, faces=faces, vert=(True, False, False), dropped=tuple(z[d] for d in walls),
                      picked=(lab['P1'], lab['P2']),
                      zbox=tuple(3 if m.zone_label[i] in walls else 0 for i in range(len(m.zones))),
                      zkind=tuple(WALL if m.zone_label[i] in walls else 0 for i in range(len(m.zones))))


def _planner_setup():
    """Model + guard with the tower parameters of config/strategy.yaml (Max 2026-12-15: towers preferred, all 4)."""
    from adaptive_strategy import planner as pl
    from adaptive_strategy.rules import build_guard
    from table_sim import headless
    params = headless.load_params(os.path.join(HERE, '..', 'config', 'strategy.yaml'))
    w, m = make()
    m.tower_partial_cost = float(params.get('tower_partial_cost', 0.0))
    pl.POT_TOWER_W = float(params.get('plan_pot_tower_w', pl.POT_TOWER_W))
    return params, m, build_guard(m, params['drop_rules'])


def test_tower_preferred_with_flip_face_load():
    from adaptive_strategy.planner import plan
    params, m, g = _planner_setup()
    assert params['tower_partial_cost'] == 0 and params['plan_pot_tower_w'] >= 1.0
    s = _tower_state(m, 30.0)
    acts, _ = plan(m, s, g, 150, 14)
    assert acts and acts[0][0] == 'drop' and m.zones[acts[0][1]].shape == 'circle', acts[:3]   # no pick first (the old 1 pt/box tower penalty)
    # a tower drop is legal and costs no risk points any more
    t = apply(m, s, acts[0], g)
    assert t is not None and t.risk_cost == s.risk_cost


def test_plan_reaches_four_towers():
    from adaptive_strategy.planner import plan
    from adaptive_strategy.plan_state import TOWER
    _params, m, g = _planner_setup()
    for t0 in (10.0, 30.0):                       # time allows the 4th tower (extra stack + flip)
        s = _tower_state(m, t0)
        acts, _ = plan(m, s, g, 150, 14)
        for a in acts:
            s = apply(m, s, a, g)
        assert sum(1 for k in s.zkind if k == TOWER) == 4, [(a[0], m.zone_label[a[1]] if a[0] == 'drop' else a[1:]) for a in acts]
        assert {m.zone_label[i] for i, k in enumerate(s.zkind) if k == TOWER} == {'YC1', 'YC2', 'YC3', 'YC4'}


def test_tower_sweep_for_any_load():
    """A standing load not from P1/P2 (e.g. P6): first tower at an end of the free circles, then the next one
    along - never YC1 then YC4 (Max, 2026-12-15)."""
    from adaptive_strategy.planner_brain import PlannerBrain
    from table_sim import headless
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    params = headless.load_params(os.path.join(HERE, '..', 'config', 'strategy.yaml'))
    b = PlannerBrain(w.field, 'yellow', params, sim_cfg=sim)
    m = b.model
    g = b.guard
    zi = {m.zone_label[i]: i for i in range(len(m.zones))}
    ff = m.flip_face
    lab = {st.label: i for i, st in enumerate(m.stacks)}
    s0 = m.initial_state()
    zb, zk = list(s0.zbox), list(s0.zkind)
    for z in ('Y1', 'Y2', 'Y3', 'Y4'):
        zb[zi[z]], zk[zi[z]] = 3, WALL
    faces = tuple(3 if f == ff else 0 for f in range(m.n_faces))
    vert = tuple(f == ff for f in range(m.n_faces))
    s = ps_replace(s0, t=30.0, faces=faces, vert=vert, zbox=tuple(zb), zkind=tuple(zk),
                   dropped=tuple(zi[z] for z in ('Y1', 'Y3', 'Y2', 'Y4')),
                   picked=(lab['P1'], lab['P2'], lab['P6']), stacks=tuple(0 for _ in s0.stacks),
                   tsrc=lab['P6'], tlast=-1)
    assert g(s, ('drop', zi['YC2'], ff)) is False                 # not an end of the free circles
    assert g(s, ('drop', zi['YC1'], ff)) is not False
    zb[zi['YC1']] = 1
    s1 = ps_replace(s, zbox=tuple(zb), dropped=s.dropped + (zi['YC1'],), tlast=zi['YC1'],
                    faces=tuple(2 if f == ff else 0 for f in range(m.n_faces)))
    assert g(s1, ('drop', zi['YC4'], ff)) is False                # jumping to the other end
    assert g(s1, ('drop', zi['YC2'], ff)) is not False            # next along the sweep


def _race_model(opp_xy, speed, t=5.0):
    """Model at time t with a fresh opponent at opp_xy; race_eta filled like PlannerBrain._race_etas."""
    import math as _m
    w, m = make()
    m.scen = None
    m.opp_now = (t, opp_xy[0], opp_xy[1], 0.0, 0.0)
    m.race_t0, m.race_horizon = t, 60.0
    m.race_eta = {}
    for i in range(len(m.stacks)):
        if m.stacks[i].steal_zone:
            continue
        x, y = m.travel.nodes[m.stack_nodes[i]]
        d = _m.hypot(opp_xy[0] - x, opp_xy[1] - y)
        m.race_eta[i] = t + (0.0 if d <= 0.15 else d / speed)
    return m


def _pick_cost(m, label, t=5.0):
    """(denial bonus, risk cost) of picking stack `label` onto face 1 from the home node at time t."""
    from adaptive_strategy.plan_state import apply
    si = next(i for i, st in enumerate(m.stacks) if st.label == label)
    s0 = ps_replace(m.initial_state(t=t))
    ns = apply(m, s0, ('pick', si, 1), check_home=False, check_scen=False)
    return si, ns


def test_race_penalty_and_denial():
    from adaptive_strategy.scenarios import ScenarioSet  # noqa: F401  (denial needs scenarios; checked via fbonus)
    # opponent standing at P9 (fast or not, ETA 0): the pick of P9 is a lost race
    w, m = make()
    p9 = next(i for i, st in enumerate(m.stacks) if st.label == 'P9')
    x, y = m.travel.nodes[m.stack_nodes[p9]]
    base = _pick_cost(_race_model((x + 3.0, y + 3.0), 0.3), 'P9')[1]       # opponent far away: no race
    near = _pick_cost(_race_model((x, y), 1.0), 'P9')[1]
    assert near is not None and base is not None
    assert near.risk_cost >= base.risk_cost + 6.0 - 1e-6, (near.risk_cost, base.risk_cost)
    # slow far opponent: its ETA is much later than ours -> no race cost
    mm = _race_model((x - 1.0, y), 0.3)                  # 1 m away at 0.3 m/s: ~3.3 s... still below ours?
    mm.race_eta = {k: v + 30.0 for k, v in mm.race_eta.items()}   # (very slow: arrives long after us)
    slow = _pick_cost(mm, 'P9')[1]
    assert slow.risk_cost <= base.risk_cost + 1e-6
    # denial: fbonus is dropped when we lose the race, kept otherwise
    w2, m2 = make()
    class _Sc:  # one scenario: the opponent empties every stack 6 s after our start
        def __init__(self, n):
            self.prob, self.take = 1.0, [11.0] * n
        def pos_at(self, t):
            return (9.0, 9.0)
    class _SS:
        def __init__(self, n):
            self.scenarios = [_Sc(n)]
        def p_taken(self, si, t):
            return 0.0
    m2.scen = _SS(len(m2.stacks)); m2.deny_w = 2.0
    m2.opp_now = None
    m2.race_t0, m2.race_horizon = 5.0, 60.0
    far = _pick_cost(m2, 'P9')[1]
    assert far.fbonus[1] > 0, far.fbonus
    m2.race_eta = {p9: 5.0}                              # opponent already there
    lost = _pick_cost(m2, 'P9')[1]
    assert lost.fbonus[1] == 0.0 and lost.risk_cost >= far.risk_cost + 6.0 - 1e-6
    m2.race_horizon = 1.0                                # beyond the horizon: today's model
    assert _pick_cost(m2, 'P9')[1].fbonus[1] > 0
    m2.race_horizon = 60.0
    m2.scen_exempt = {p9}                                # steal blocker: no cost, still no denial
    ex = _pick_cost(m2, 'P9')[1]
    assert ex.fbonus[1] == 0.0 and ex.risk_cost <= far.risk_cost + 1e-6
    print('race penalty ok')


def test_opp_speed_estimator():
    from adaptive_strategy.opponent_tracker import OppSpeedEstimator, OpponentEstimate
    e = OppSpeedEstimator(prior=0.6, lo=0.3, hi=1.5)
    o = OpponentEstimate()
    o.seen_ever, o.visible, o.sigma = True, True, 0.05
    o.vx, o.vy = 0.0, 0.05                               # standing still: ignored
    for _ in range(100):
        e.update(o, 0.1)
    assert e.speed == 0.6 and e.n == 0
    o.vx, o.vy = 1.0, 0.0                                # fast opponent
    for _ in range(100):
        e.update(o, 0.1)
    assert 0.95 < e.speed <= 1.0
    o.vx = 3.0                                           # absurd sample: clamped
    for _ in range(300):
        e.update(o, 0.1)
    assert e.speed <= 1.5 + 1e-9
    o.vx = 0.35                                          # slow: relaxes slowly, not below the floor
    for _ in range(40):
        e.update(o, 0.1)
    assert 0.35 < e.speed < 1.5
    for _ in range(2000):
        e.update(o, 0.1)
    assert 0.3 <= e.speed < 0.4
    o.sigma = 2.0                                        # poor fix: no learning
    o.vx = 1.2
    s = e.speed
    e.update(o, 0.1)
    assert e.speed == s
    print('opp speed estimator ok')
