"""World-level tests of PREPARE_PICK, the sensor model and the loss injection (no ROS, no physics loop)."""
import os

import yaml

from table_sim.field import Field
from table_sim.world import World, PICK, DROP, PREPARE_PICK, S_PICKED, S_EMPTY, S_UNSEEN

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', 'config')


def make_world(**tool):
    field = Field(os.path.join(CFG, 'field_2027.yaml'))
    with open(os.path.join(CFG, 'sim.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    cfg['tool'].update(tool)
    w = World(field, cfg, 'yellow', seed=3)
    w.start_match()
    return w


def put(w, x, y, th):
    r = w.robots['us']
    r.x, r.y, r.th = x, y, th
    w.update_sensors('us')
    return r


def at_spot(w, name='Y_hi_1', pre=False):
    sp = w.field.pick_spots(w.field.stack(name), w.models['us'].r_in)[0]
    return put(w, sp.pre_x if pre else sp.x, sp.pre_y if pre else sp.y, sp.face_heading)


def run(w, mode, face=0, t=2.0):
    ok, why = w.request_action('us', face, mode)
    assert ok, why
    for _ in range(int(t / 0.05)):
        w.step(0.05)
        res = w.pop_result('us')
        if res is not None:
            return res
    raise AssertionError('no result')


def test_prepare_pick_reports_stack_height():
    w = make_world()
    at_spot(w, pre=True)
    w.stacks['Y_hi_1'] = 2
    res = run(w, PREPARE_PICK)
    assert res.success and res.count == 2
    put(w, 1.0, 1.0, 0.0)                              # nothing in front of face 0
    assert run(w, PREPARE_PICK).count == 255


def test_prepare_pick_is_face_0_only_and_needs_room():
    w = make_world()
    at_spot(w, pre=True)
    assert not w.request_action('us', 1, PREPARE_PICK)[0]
    w.robots['us'].faces[0] = 3
    assert not w.request_action('us', 0, PREPARE_PICK)[0]


def test_pick_without_prepare_still_works():
    w = make_world()
    at_spot(w)
    res = run(w, PICK)
    assert res.success and res.count == 3 and w.stacks['Y_hi_1'] == 0


def test_vl53_sees_a_spot_in_its_field_only():
    w = make_world()
    put(w, 0.25, 1.0, 0.0)                              # P1 is 62 deg off the face normal
    assert w.spot_states()[0]['state'] == S_UNSEEN and w.spot_states()[0]['age_s'] == -1.0
    put(w, 0.25, 1.0, 1.08)                             # turned toward it
    s = w.spot_states()[0]
    assert s['name'] == 'Y_hi_1' and s['state'] == 5 and 0 <= s['age_s'] < 0.1     # BOX_3
    put(w, 0.25, 1.0, -2.0)                             # looked away: the last state stays, ageing
    w.step(0.5)
    s = w.spot_states()[0]
    assert s['state'] == 5 and s['age_s'] >= 0.5


def test_spot_emptied_event_only_when_someone_else_took_it():
    w = make_world()
    put(w, 0.25, 1.0, 1.08)
    w.inject('opponent_takes', name='Y_hi_1')
    w.step(0.05)
    assert w.spot_states()[0]['state'] == S_EMPTY
    assert [e['arg'] for e in w.sensor_events if e['event'] == 4] == [0]
    w2 = make_world()                                   # our own pick: PICKED, then empty, no event
    at_spot(w2)
    run(w2, PICK)
    assert w2.spot_states()[0]['state'] == S_PICKED
    put(w2, 0.25, 1.0, 1.08)
    w2.step(0.05)
    assert w2.spot_states()[0]['state'] == S_EMPTY and not w2.sensor_events


def test_slip_pick_reports_the_height_but_holds_less():
    w = make_world()
    w.inject('slip')
    at_spot(w)
    res = run(w, PICK)
    assert res.success and res.count == 3
    assert w.robots['us'].faces[0] == 2 and w.stacks['Y_hi_1'] == 1
    ev = w.load_state()['events'][-1]
    assert ev['kind'] == 'pick_failed' and ev['count'] == 2 and ev['spot'] == 'P1'
    put(w, 0.25, 1.0, 1.08)
    s = w.spot_states()[0]
    assert s['state'] == 3 and s['reappeared']          # BOX_1 seen again after PICKED


def test_push_over_leaves_a_free_pile():
    w = make_world()
    w.inject('push_over')
    at_spot(w)
    res = run(w, PICK)
    assert res.success and res.count == 0 and w.robots['us'].faces[0] == 0 and w.stacks['Y_hi_1'] == 0
    (fb,) = w.free_boxes()
    assert fb['state'] == 5 and fb['x'] != 0.75 and not fb['in_opponent_zone']      # BOX_3 next to the spot


def test_transit_loss_and_failed_drop():
    w = make_world()
    r = put(w, 1.0, 1.0, 0.0)
    r.faces[0] = 3
    w.inject('transit_loss', face=0)
    assert r.faces[0] == 2 and len(w.free_boxes()) == 1
    assert w.load_state()['events'][-1]['kind'] == 'box_lost'
    w.inject('drop_fail')
    res = run(w, DROP)
    assert not res.success and r.faces[0] == 2
    assert w.load_state()['events'][-1]['kind'] == 'drop_failed'


def test_loss_probabilities_are_seeded_and_off_by_default():
    w = make_world()
    assert (w.p_slip, w.p_push, w.p_transit) == (0, 0, 0)
    a, b = make_world(pick_slip_prob=0.5), make_world(pick_slip_prob=0.5)
    ra = [a._pick_loss() for _ in range(20)]
    assert ra == [b._pick_loss() for _ in range(20)] and 'slip' in ra and None in ra


def test_load_state_is_the_shared_json_shape():
    w = make_world()
    L = w.load_state()
    assert set(L) == {'door', 'flip_back_pending', 'faces', 'events'}
    assert set(L['faces'][0]) == {'face', 'count', 'vertical', 'slots', 'health', 'busy', 'uncertain'}
