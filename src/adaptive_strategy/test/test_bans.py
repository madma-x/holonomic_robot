"""Ban durations by reason, the tight pick rule, home replanning and scouting viewpoints.

Run: PYTHONPATH=src/table_sim:src/adaptive_strategy python3 -m pytest src/adaptive_strategy/test/test_bans.py
"""
import math
import os
import sys

import yaml
from dataclasses import replace as ps_replace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'table_sim', 'test'))
import test_scoring as ts  # noqa: E402

from adaptive_strategy.core import Observation  # noqa: E402
from adaptive_strategy.planner_brain import PlannerBrain  # noqa: E402
from adaptive_strategy.scout import Viewpoints  # noqa: E402


def params():
    with open(os.path.join(HERE, '..', 'config', 'strategy.yaml')) as fh:
        d = yaml.safe_load(fh)
    p = dict(d['strategy_node']['ros__parameters'])
    return p


def brain(cls=PlannerBrain):
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    b = cls(w.field, 'yellow', params(), sim_cfg=sim) if cls is PlannerBrain else cls(w.field, 'yellow', params())
    return w, b


def obs(t, pose=(0.25, 1.0, 0.0), cam=None):
    return Observation(t, True, 85.0 - t, pose, None, -math.pi, 0.0, math.pi, cam, False, None)


def set_opp(b, x, y, vx=0.0, vy=0.0, visible=True):
    o = b.tracker.opp
    o.x, o.y, o.vx, o.vy, o.sigma, o.visible, o.seen_ever = x, y, vx, vy, 0.05, visible, True


# ----------------------------------------------------------------- bans
def test_no_flat_extension():
    """A skip the core sets itself keeps its own duration (the old +15 s extension is gone)."""
    _, b = brain()
    b._skip_until['P1'] = 1.5
    assert 'P1' in b._banned(0.0)
    assert b._skip_until['P1'] == 1.5
    assert 'P1' not in b._banned(1.6)


def test_registered_ban_durations_and_escalation():
    _, b = brain()
    st = b.field.stacks[0]
    b._register_ban(st.name, b.take_ban, 'take', 10.0, (st.x, st.y))
    assert b.take_ban == 3.0
    assert st.name in b._banned(12.9)
    assert st.name not in b._banned(13.1)
    # repeated opponent-caused stuck drops of one of our zones: never banned (Max, 2026-12-15)
    z = b.model.zones[0]
    b.target_kind, b.target_obj, b.pose = 'drop', z, (z.x, z.y, 0.0)
    set_opp(b, z.x + 0.3, z.y)
    for k in range(4):
        b._stuck_drop(obs(20.0 + 20 * k))
        assert z.name not in b._skip_until


def test_take_ban_lifted_when_camera_sees_it_full_and_opponent_away():
    _, b = brain()
    st = b.field.stacks[0]
    b._register_ban(st.name, b.take_ban, 'take', 10.0, (st.x, st.y))
    set_opp(b, st.x + 0.1, st.y)                       # opponent still at it: stays banned
    b.belief.on_camera({st.name: 3}, 10.5)
    assert st.name in b._banned(10.6)
    set_opp(b, st.x + 1.5, st.y)                       # opponent gone, camera sees it full: lifted
    b.belief.on_camera({st.name: 3}, 11.0)
    assert st.name not in b._banned(11.1)


def test_stuck_drop_with_nobody_near_gets_a_short_ban_only():
    """Our own drop zones (Max, 2026-12-15): nobody near -> short timed ban, never 'impossible'."""
    _, b = brain()
    z = b.model.zones[0]
    b.target_kind, b.target_obj, b.pose = 'drop', z, (1.5, 1.0, 0.0)    # far from the opponent (not visible)
    b.faces = [3, 0, 0]
    b._stuck_drop(obs(30.0))
    assert abs(b._skip_until[z.name] - (30.0 + b.drop_stuck_ban)) < 1e-6
    assert z.name not in b._impossible_names()
    assert b._drop_retry_offset.get(z.name) == 1


def test_stuck_drop_with_opponent_close_is_not_banned():
    """Opponent close: no ban (it blocks any path anyway), just retry."""
    _, b = brain()
    z = b.model.zones[0]
    b.target_kind, b.target_obj, b.pose = 'drop', z, (1.5, 1.0, 0.0)
    b._opp_close_to_us = lambda: True
    b._stuck_drop(obs(30.0))
    assert z.name not in b._skip_until
    assert z.name not in b._impossible_names()


def test_stuck_pick_with_nobody_near_gets_a_short_ban_only():
    """Picks like our drop zones (Max, 2026-12-15): nobody near -> pick_stuck_ban_s timed ban, never 'impossible'."""
    _, b = brain()
    st = b.field.stacks[0]
    b.target_kind, b.target_obj, b.pose = 'pick', st, (1.5, 1.0, 0.0)
    b.faces = [3, 0, 0]
    for side in range(b._n_sides('pick', st)):
        b._spot_side = side
        b._stuck_pick(obs(30.0))
    assert abs(b._skip_until[st.name] - (30.0 + b.pick_stuck_ban)) < 1e-6
    assert b.pick_stuck_ban == 5.0
    assert st.name not in b._impossible_names()
    assert st.name in b._banned(34.0)
    assert st.name not in b._banned(35.1)                                # comes back, load unchanged
    assert b._incumbent is None


def test_stuck_pick_with_opponent_close_keeps_the_escalating_ban():
    _, b = brain()
    st = b.field.stacks[0]
    b.target_kind, b.target_obj, b.pose = 'pick', st, (1.5, 1.0, 0.0)
    b._spot_side = 0
    b._opp_close_to_us = lambda: True
    for sp in range(b._n_sides('pick', st)):
        b._spot_side = sp
        b._stuck_pick(obs(30.0))
    assert b._ban_info.get(st.name, {}).get('kind') == 'stuck_opp' or st.name not in b._skip_until


def test_blocked_time_not_counted_without_a_nav_goal():
    """The stuck watchdog must not blame a target the robot was never sent to (goal_live False)."""
    _, b = brain()
    b.pose = (0.5, 0.5, 0.0)
    b._prev_xy = None
    for live, grows in ((False, False), (None, True), (True, True)):
        b.blocked_t, b._prev_xy, b._goal_live = 0.0, None, live
        for _ in range(5):
            b._goto(1.5, 1.0, 0.0, 0.1, plan=False)
        assert (b.blocked_t > 0.0) == grows, live


def test_goal_live_is_read_from_the_observation():
    _, b = brain()
    o = obs(10.0)
    assert o.goal_live is None
    o.goal_live = False
    b.step(o, 0.05)
    assert b._goal_live is False


def test_plan_robust_drops_an_illegal_incumbent():
    """`flip drop:YC1` with nothing loaded (the old incumbent tail after a banned pick) must not be kept."""
    from adaptive_strategy.planner import plan_robust
    _, b = brain()
    m = b.model
    s0 = m.initial_state()
    zi = next(i for i, l in enumerate(m.zone_label) if l == 'YC1')
    inc = [('flip', m.flip_face), ('drop', zi, m.flip_face), ('home',)]
    assert all(a == 0 for a in s0.faces)
    acts, info = plan_robust(m, s0, b.guard, b.scen, incumbent=inc, hysteresis=1000.0)
    assert not info.get('kept_incumbent')
    assert acts[:2] != inc[:2]


def test_pick_no_stack_in_reach_zeroes_belief_without_ban():
    _, b = brain()
    st = b.field.stacks[0]
    assert b.belief._count[st.name] > 0
    b._pick_failed(st, 'no stack in reach')
    assert b.belief._count[st.name] == 0.0
    assert st.name not in b._skip_until


# ------------------------------------------------- tight rule replaces the pre-pose deferral
def test_opponent_at_pre_pose_does_not_defer_a_pick_for_the_planner():
    w, planner = brain()
    st = next(s for s in w.field.stacks if s.label == 'P5')
    sp = planner._spot_for('pick', st)
    set_opp(planner, sp.pre_x, sp.pre_y)
    assert planner._pick_goal_blocked(st, sp) is False


def test_other_approach_side_is_tried_first():
    w, b = brain()
    st = next(s for s in w.field.stacks if s.label == 'P5')
    assert len(st.approach) == 2
    b.pose = (0.5, 1.0, 0.0)
    first = b._spot_for('pick', st)
    side0 = b._spot_side
    set_opp(b, first.pre_x, first.pre_y)                                 # opponent on that side's pre-pose
    second = b._spot_for('pick', st)
    assert b._spot_side != side0 and (second.x, second.y) != (first.x, first.y)


# ------------------------------------------------------- home replanning
def test_parked_at_home_replans_and_switches_away():
    _, b = brain()
    b.pose = (0.25, 1.0, 0.0)
    o = obs(5.0)
    b.target_kind = 'home'
    b._last_plan_t = -1e9
    assert b._watch_home(o) is True                                      # full table, 80 s left: do something
    assert b._pending is not None and b._pending[0] != 'home'
    assert b.target_kind is None


def test_no_home_replan_when_time_is_short():
    _, b = brain()
    b.pose = (0.25, 1.0, 0.0)
    b.target_kind = 'home'
    b._last_plan_t = -1e9
    o = Observation(83.0, True, 2.0, b.pose, None, -math.pi, 0.0, math.pi, None, False, None)
    assert b._watch_home(o) is False


# ------------------------------------------------------------- scouting
def test_viewpoint_camera_sees_what_it_claims():
    """Every claimed target is in World.camera_view from the viewpoint pose."""
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    r = w.robots['us']
    vp = Viewpoints(w.field, 'yellow', sim['camera'], r.model.face_angles, 0.15)
    assert len(vp.positions) > 20
    groups = {
        'bottom edge': ['P2', 'P4', 'P8', 'P10'], 'top edge': ['P1', 'P3', 'P7', 'P9'],
        'centre': ['P5', 'P6'], 'enemy piles': [s.name for s in w.field.stacks if s.steal_zone and w.field.zone(s.steal_zone).team == 'blue'],
    }
    by_label = {s.label: s for s in w.field.stacks}
    n_seen = 0
    for name, labels in groups.items():
        targets = [by_label.get(l) or w.field.stack(l) for l in labels]
        best = vp.best((0.25, 1.0), 0.0, targets, 0.8, time_cost=0.0)
        assert best is not None, name
        x, y, th, seen = best
        r.x, r.y, r.th = x, y, th
        view = w.camera_view('us')
        for s in seen:
            assert s.name in view, (name, s.name, x, y, th)
            n_seen += 1
    assert n_seen >= 8


def test_viewpoints_are_clear_of_obstacles():
    w = ts.make_world()
    vp = Viewpoints(w.field, 'yellow', {}, (0.0, 2.1, 4.2), 0.15)
    import numpy as np
    from table_sim.geometry import closest_point_on_poly
    for (x, y) in vp.positions:
        for s in w.field.stacks:
            if not s.steal_zone:
                assert closest_point_on_poly(np.array([x, y]), np.asarray(s.poly))[1] > 0.15
        assert 0.19 < x < w.field.length - 0.19 and 0.19 < y < w.field.width - 0.19


def test_look_is_not_started_before_the_endgame_and_needs_time():
    _, b = brain()
    b.pose = (1.5, 1.0, 0.0)
    s0 = b._plan_state(obs(10.0, b.pose))
    assert b._maybe_look(obs(10.0, b.pose), s0, [('home',)], b.guard) is None      # before scout_from_s
    late = Observation(75.0, True, 10.0, b.pose, None, -math.pi, 0.0, math.pi, None, False, None)
    s0 = b._plan_state(late)
    assert b._maybe_look(late, s0, [('home',)], b.guard) is None                    # 10 s left: no time for a door


def test_look_at_stale_enemy_piles_once_every_p_is_gone_then_finishes_when_seen():
    w, b = brain()
    t = 45.0
    for st in b.field.stacks:
        if st.steal_zone:
            b.belief._count[st.name], b.belief._last_seen[st.name] = (3.0 if st.steal_zone.startswith('B') else 0.0), 5.0
        else:
            b.belief._count[st.name], b.belief._last_seen[st.name] = 0.0, 30.0       # seen empty
    b.pose = (1.5, 1.0, 0.0)
    o = Observation(t, True, 40.0, b.pose, None, -math.pi, 0.0, math.pi, None, False, None)
    s0 = b._plan_state(o)
    vp = b._maybe_look(o, s0, [('home',)], b.guard)
    assert vp is not None, 'should scout the enemy piles'
    names = b._look['names']
    assert names and all(n.startswith('S_B') for n in names)
    # the camera at the viewpoint really sees them (World geometry)
    r = w.robots['us']
    r.x, r.y, r.th = vp
    assert all(n in w.camera_view('us') for n in names)
    # once the camera has read them, the look ends and the target is cleared
    b.target_kind = 'look'
    cam = {n: 3 for n in names}
    b.belief.on_camera(cam, t + 0.5)
    o2 = Observation(t + 0.5, True, 39.5, vp, None, -math.pi, 0.0, math.pi, cam, False, None)
    b.pose = vp
    cmd = b._look_step(o2, 0.05)
    assert b.target_kind is None and b._look is None and cmd.goal_pose is None


def test_no_look_when_a_full_stack_was_just_seen():
    w, b = brain()
    t = 45.0
    for st in b.field.stacks:
        b.belief._count[st.name], b.belief._last_seen[st.name] = 0.0, 30.0
    b.belief._count['mid_hi'], b.belief._last_seen['mid_hi'] = 3.0, 44.0           # P5 confirmed full
    b.pose = (1.5, 1.0, 0.0)
    o = Observation(t, True, 40.0, b.pose, None, -math.pi, 0.0, math.pi, None, False, None)
    s0 = b._plan_state(o)
    assert b._maybe_look(o, s0, [('home',)], b.guard) is None


# ------------------------------------------------------------- steal look
def _steal_blocked_belief(b, t, p_counts):
    """Enemy piles full and freshly seen; table stacks: label -> (count, last_seen); the rest empty and seen."""
    for st in b.field.stacks:
        if st.steal_zone:
            b.belief._count[st.name], b.belief._last_seen[st.name] = (3.0 if st.steal_zone.startswith('B') else 0.0), t - 1.0
        else:
            c, seen = p_counts.get(st.label, (0.0, t - 1.0))
            b.belief._count[st.name], b.belief._last_seen[st.name] = c, seen


def test_steal_look_at_uncertain_blocking_stack():
    w, b = brain()
    t = 40.0
    _steal_blocked_belief(b, t, {'P1': (3.0, 5.0)})          # P1 believed full, last seen long ago
    b.pose = (1.5, 1.0, 0.0)
    o = Observation(t, True, 85.0 - t, b.pose, None, -math.pi, 0.0, math.pi, None, False, None)
    s0 = b._plan_state(o)
    vp = b._maybe_look(o, s0, [('home',)], b.guard)
    assert vp is not None, 'should go and look at P1'
    p1 = next(s.name for s in b.field.stacks if s.label == 'P1')
    assert p1 in b._look['names']
    r = w.robots['us']
    r.x, r.y, r.th = vp
    assert p1 in w.camera_view('us')
    # the look ends when the camera reads it empty, and the steal is then allowed by the guard
    b.target_kind = 'look'
    b.belief.on_camera({p1: 0}, t + 0.5)
    o2 = Observation(t + 0.5, True, 84.5 - t, vp, None, -math.pi, 0.0, math.pi, {p1: 0}, False, None)
    b.pose = vp
    b._look_step(o2, 0.05)
    assert b._look is None
    assert b._steal_look_targets(o2) == []
    s1 = b._plan_state(o2)
    i_steal = next(i for i, st in enumerate(b.model.stacks) if st.steal_zone and st.steal_zone.startswith('B'))
    assert b.guard(s1, ('pick', i_steal, 0))


def test_no_steal_look_when_blocker_confirmed_empty_or_full_or_no_time():
    w, b = brain()
    b.pose = (1.5, 1.0, 0.0)
    t = 40.0
    mk = lambda tt: Observation(tt, True, 85.0 - tt, b.pose, None, -math.pi, 0.0, math.pi, None, False, None)  # noqa: E731
    _steal_blocked_belief(b, t, {})                           # every P seen empty: nothing to look at
    assert b._maybe_look(mk(t), b._plan_state(mk(t)), [('home',)], b.guard) is None
    assert b._steal_look_targets(mk(t)) == []
    _steal_blocked_belief(b, t, {'P1': (3.0, t - 2.0)})       # P1 freshly seen full: the plan picks it
    assert b._steal_look_targets(mk(t)) == []
    _steal_blocked_belief(b, 70.0, {'P1': (3.0, 5.0)})        # uncertain, but 15 s left: no time
    assert b._maybe_look(mk(70.0), b._plan_state(mk(70.0)), [('home',)], b.guard) is None
    _steal_blocked_belief(b, 10.0, {'P1': (3.0, 1.0)})        # too early in the match
    assert b._steal_look_targets(mk(10.0)) == []


def test_parked_robot_with_uncertain_blocker_goes_to_look():
    w, b = brain()
    t = 40.0
    _steal_blocked_belief(b, t, {'P1': (3.0, 5.0)})
    b.pose = (0.25, 1.0, 0.0)
    b.target_kind = 'home'
    o = Observation(t, True, 85.0 - t, b.pose, None, -math.pi, 0.0, math.pi, None, False, None)
    b._last_plan_t = t - 5.0
    b._plan_sig = b._obs_sig(o)                               # nothing changed since the last plan
    assert b._watch_home(o) is True
    assert b._pending is not None and b._pending[0] == 'look'


# ----------------------------------------------------------------- loose boxes
def _free_box(b, x, y, t=10.0):
    b.belief.on_free_boxes([{'id': 7, 'in_opponent_zone': False, 'state': 3, 'x': x, 'y': y, 'yaw': 0.0, 'age_s': 0.0}], t)
    return b.belief.dyn['fb7']


def test_loose_box_nothing_else_far_single():
    """With no pick left in the plan a single far box is picked (any distance); with a pick left the old
    rule applies; too little time left -> not picked."""
    _, b = brain()
    b.pose = (0.3, 1.0, 0.0)
    box = _free_box(b, 2.7, 1.8)                          # ~2.5 m away, single box
    st = next(i for i, s in enumerate(b.model.stacks) if not s.steal_zone)
    home = [('home',)]
    assert b._loose_box(obs(30.0), [('pick', st, 1)]) is None             # a pick is left: single box far -> no
    assert b._loose_box(obs(30.0), home) is box                          # nothing else: yes
    assert b._loose_box(obs(30.0), []) is box
    assert b._loose_box(obs(30.0), [('drop', 0, 0)]) is box              # drops left but no pick: still nothing else
    box2 = b.belief.dyn['fb7']                            # same box, now seen close by
    _free_box(b, 0.9, 1.3, 64.0)
    assert b._loose_box(obs(64.0), home) is box2                         # 21 s left: no 25 s cut-off, time is enough
    assert b._loose_box(obs(64.0), [('pick', st, 1)]) is None            # ...but with a pick left the cut-off stays
    _free_box(b, 2.7, 1.8, 80.0)                                         # seen again, far away
    late = b._loose_box(obs(80.0), home)                                 # 5 s left: no time to pick, drop and get home
    assert late is None
    assert b._skip_until.get('fb7', 0) > 80.0


# ------------------------------------------------------------- tower sweep (Max: never back over a standing box)
def _team_brain(team):
    w = ts.make_world()
    with open(os.path.join(ts.CFG, 'sim.yaml')) as fh:
        sim = yaml.safe_load(fh)
    return PlannerBrain(w.field, team, params(), sim_cfg=sim)


def test_guard_tower_start_pure():
    """Rule only (no unlock rules): refuses the wrong end, allows the right one, both teams."""
    from adaptive_strategy.rules import build_guard
    for team in ('yellow', 'blue'):
        b = _team_brain(team)
        m, ff = b.model, b.model.flip_face
        g = build_guard(m, [{'tower_start': {'P1': 'YC1', 'P2': 'YC4'}}])
        yc = {l[-1]: i for i, l in enumerate(m.zone_label) if l[-2] == 'C'}
        lab = {s.label: i for i, s in enumerate(m.stacks)}
        s = ps_replace(m.initial_state(), tsrc=lab['P1'])
        assert not g(s, ('drop', yc['4'], ff)) and g(s, ('drop', yc['1'], ff)) and g(s, ('drop', yc['3'], ff)) is False
        s = ps_replace(s, tsrc=lab['P2'])
        assert not g(s, ('drop', yc['1'], ff)) and g(s, ('drop', yc['4'], ff))
        s1 = ps_replace(ps_replace(s, tsrc=lab['P1']), tlast=yc['1'])      # YC1 down: only further up the sweep
        assert g(s1, ('drop', yc['2'], ff)) and not g(s1, ('drop', yc['3'], ff)) and not g(s1, ('drop', yc['4'], ff))
        s4 = ps_replace(s, tlast=yc['4'])                                    # P2 load, YC4 down: YC3, YC2 only
        assert g(s4, ('drop', yc['3'], ff)) and not g(s4, ('drop', yc['2'], ff)) and not g(s4, ('drop', yc['1'], ff))
        s = ps_replace(s, tsrc=lab['P3'])                       # other stacks: today's rules
        assert g(s, ('drop', yc['1'], ff)) and g(s, ('drop', yc['4'], ff))
        s = ps_replace(s, tsrc=-1)
        assert g(s, ('drop', yc['1'], ff)) and g(s, ('drop', yc['4'], ff))


class _Z:
    def __init__(self, label):
        self.label, self.shape = label, 'circle'


def test_slot_order_follows_zone_started_from():
    for team, pre in (('yellow', 'Y'), ('blue', 'B')):
        b = _team_brain(team)
        b.target_kind = 'drop'
        for src in ('P1', 'P2'):                                # load from either end: the ZONE decides
            b._flip_src, b._sweep_dir = src, None
            b._incumbent = []
            b.target_obj = _Z(pre + 'C4')
            down = b._slot_pref()
            b.target_obj = _Z(pre + 'C1')
            b._sweep_dir = None
            up = b._slot_pref()
            assert down[0] != up[0] and down == up[::-1], (team, src)
            assert down[0] == (2 if team == 'yellow' else 0), (team, src, down)   # YC4: left box first
            assert up[0] == (0 if team == 'yellow' else 2), (team, src, up)        # YC1: right box first


def test_p1_load_plans_towers_from_yc1():
    """Owner's sim: P1 on the flip face, Y1-Y4 built, P1/P2 picked -> towers start at YC1 and sweep up."""
    from adaptive_strategy.planner import plan
    for team in ('yellow', 'blue'):
        b = _team_brain(team)
        m, ff = b.model, b.model.flip_face
        lab = {s.label: i for i, s in enumerate(m.stacks)}
        base = m.initial_state()
        dropped = tuple(i for i, l in enumerate(m.zone_label) if l[-1] in '1234' and l[-2] != 'C')
        s = ps_replace(base, t=30.0, node=m.stack_nodes[lab['P1']], faces=tuple(3 if f == ff else 0 for f in range(len(base.faces))),
                       dropped=dropped, picked=(lab['P1'], lab['P2']), tsrc=lab['P1'],
                       zbox=tuple(3 if i in dropped else 0 for i in range(len(m.zones))))
        acts, _ = plan(m, s, b.guard, 150, 14)
        towers = [m.zone_label[a[1]][-3:] for a in acts if a[0] == 'drop' and m.zones[a[1]].shape == 'circle']
        assert towers[:3] == ['YC1', 'YC2', 'YC3'] or towers[:3] == ['BC1', 'BC2', 'BC3'], (team, towers)


# ------------------------------------------------ opponent dwell lowers belief, never zeroes it
def _dwell(b, name, secs, t0=30.0, dt=0.1):
    st = b.field.stack(name)
    set_opp(b, st.x, st.y)
    t = t0
    while t < t0 + secs:
        b._observe(obs(t))
        t += dt
    return t


def test_opponent_dwell_lowers_belief_but_never_zeroes():
    _, b = brain()
    name = next(s.name for s in b.field.stacks if s.label == 'P5')
    b.belief._count[name], b.belief._last_seen[name] = 3.0, 29.0
    b._dock_t = 29.9
    _dwell(b, name, 0.8)
    c1 = b.belief._count[name]
    assert 0.5 <= c1 < 3.0, c1
    assert b.belief._last_seen[name] <= 31.0 - b.steal_recheck_s     # uncertain: a look may check it
    _dwell(b, name, 6.0, t0=30.9)
    c2 = b.belief._count[name]
    assert c2 >= b.taken_floor - 1e-9 and c2 <= c1                  # longer dwell: lower, floored
    assert b.belief._count[name] >= 0.5                             # the steal guard still counts it


def test_dwelled_stack_is_a_steal_look_target():
    _, b = brain()
    t = 45.0
    _steal_blocked_belief(b, t, {})
    name = next(s.name for s in b.field.stacks if s.label == 'P5')
    b.belief._count[name], b.belief._last_seen[name] = 3.0, t - 1.0     # seen full a second ago
    b._dock_t = t - 0.1
    _dwell(b, name, 0.8, t0=t)
    cand = b._steal_look_targets(obs(t + 1.0))
    assert name in [c[1].name for c in cand]


def test_camera_empty_still_zeroes_after_dwell():
    _, b = brain()
    name = next(s.name for s in b.field.stacks if s.label == 'P5')
    b.belief._count[name], b.belief._last_seen[name] = 3.0, 29.0
    b._dock_t = 29.9
    _dwell(b, name, 0.8)
    b.belief.on_camera({name: 0}, 31.0)
    assert b.belief._count[name] == 0.0


def test_steal_blocker_seen_full_is_exempt_from_scenario_refusal():
    """A table stack seen full that blocks the steal may be picked whatever the scenario model predicts."""
    _, b = brain()
    st = next(s for s in b.model.stacks if s.label == 'P5')
    pile = next(s for s in b.model.stacks if s.steal_zone and b.field.zone(s.steal_zone).team != 'yellow')
    b.belief._count[pile.name] = 3.0
    b.belief._count[st.name], b.belief._last_seen[st.name] = 3.0, 40.0
    i = b.model.stacks.index(st)
    assert i in b._steal_blockers_seen_full(obs(45.0))                 # seen 5 s ago: exempt
    assert i not in b._steal_blockers_seen_full(obs(40.0 + b.scout_confirm + 1.0))   # stale: the look handles it
    b.belief._count[pile.name] = 0.0
    assert not b._steal_blockers_seen_full(obs(45.0))                  # nothing to steal: no exemption
