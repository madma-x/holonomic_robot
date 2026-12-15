"""FaceToolLogic: goal -> plan mapping, refusals, load updates (no ROS)."""

import pytest

from robot_application.face_tool_logic import (
    DROP, DROP_FLOOR, FLIP, PICK, PREPARE_PICK, FaceToolLogic, Plan, Refusal, flip_back_due,
)


def run(logic, face, mode, count=0, ok=True, reason='', message='', pose=None, held=None, **kw):
    plan = logic.plan(face, mode, count, **kw)
    assert isinstance(plan, Plan), plan
    return plan, logic.complete(plan, ok, reason, message, pose=pose, held=held)


def refused(logic, face, mode, count=0):
    r = logic.plan(face, mode, count)
    assert isinstance(r, Refusal)
    return r.message


def loaded(n, vertical=False):
    logic = FaceToolLogic()
    logic.set_load({'face0': n})
    if vertical:
        run(logic, 0, FLIP)
    return logic


def test_pick_mapping_and_counts():
    logic = FaceToolLogic()
    plan, res = run(logic, 0, PICK, 2, pose=(0, 0, 0))
    assert [st.action for st in plan.steps] == ['prepare_pick_pump', 'pick_pump']   # not prepared: both
    assert (res.success, res.count) == (True, 2)
    assert 'unverified' in res.message
    plan, res = run(logic, 1, PICK)                     # no expected count: all free slots
    assert (plan.steps[0].action, plan.steps[0].args, res.count) == ('pick_side', {'face': 'face1'}, 3)
    assert logic.faces[1].count == 3
    plan, res = run(logic, 2, PICK, 9)                  # clamped to the free slots
    assert res.count == 3


def test_pick_refusals():
    logic = loaded(3)
    assert refused(logic, 0, PICK) == 'face full'
    assert refused(loaded(2, vertical=True), 0, PICK) == 'face is flipped vertical, drop all boxes first'


def test_pick_empty_and_failures():
    logic = FaceToolLogic()
    _, res = run(logic, 1, PICK, 3, ok=False, reason='empty')
    assert (res.success, res.count, logic.faces[1].count) == (True, 0, 0)
    for reason in ('misaligned', 'blocked'):
        _, res = run(logic, 1, PICK, 3, ok=False, reason=reason, message='x')
        assert (res.success, res.count) == (False, 0)
    assert logic.faces[1].count == 0


def test_two_hardware_failures_make_a_face_suspect():
    logic = FaceToolLogic()
    run(logic, 1, PICK, ok=False, reason='hardware')
    assert logic.faces[1].health == 'ok'
    run(logic, 1, PICK, ok=False, reason='blocked')
    assert logic.faces[1].health == 'suspect'
    assert isinstance(logic.plan(1, PICK), Plan)        # reported, not refused
    # a success in between resets the streak
    other = FaceToolLogic()
    run(other, 2, PICK, ok=False, reason='hardware')
    run(other, 2, PICK)
    run(other, 2, DROP)
    run(other, 2, PICK, ok=False, reason='hardware')
    assert other.faces[2].health == 'ok'


def test_horizontal_drops():
    logic = loaded(3)
    plan, res = run(logic, 0, DROP)
    assert (plan.steps[0].action, res.count, logic.faces[0].count) == ('drop_pump', 3, 0)
    logic.faces[1].count = 2
    plan, res = run(logic, 1, DROP_FLOOR)
    assert (plan.steps[0].action, plan.steps[0].args, res.count) == ('drop_side', {'face': 'face1'}, 2)
    assert refused(logic, 1, DROP) == 'face empty'


def test_drop_floor_refused_when_vertical():
    assert refused(loaded(3, vertical=True), 0, DROP_FLOOR) == \
        'face is flipped vertical, only horizontal stacks go on the floor'


def test_flip_and_flip_back():
    logic = loaded(2)
    plan, res = run(logic, 0, FLIP)
    assert (plan.steps[0].action, res.count) == ('flip', 2)
    assert logic.faces[0].vertical and logic.faces[0].slots == [True, True, False]
    plan, res = run(logic, 0, FLIP)
    assert plan.steps[0].action == 'flip_back'
    assert not logic.faces[0].vertical and logic.faces[0].count == 2


def test_flip_refusals():
    logic = FaceToolLogic()
    assert refused(logic, 0, FLIP) == 'face empty'
    logic.faces[1].count = 1
    assert refused(logic, 1, FLIP) == 'only face 0 can flip'
    assert refused(logic, 5, PICK) == 'bad face'
    assert refused(logic, 0, 9) == 'bad mode'


def test_tool_busy_same_face_only():
    logic = FaceToolLogic()
    plan = logic.plan(1, PICK)
    assert refused(logic, 1, PICK) == 'tool busy'
    assert isinstance(logic.plan(2, PICK), Plan)
    logic.complete(plan, False, 'misaligned')
    assert isinstance(logic.plan(1, PICK), Plan)


def test_vertical_slots_drop_in_order_and_last_schedules_flip_back():
    logic = loaded(3, vertical=True)
    seen = []
    for _ in range(3):
        plan, res = run(logic, 0, DROP, 1)
        seen.append((plan.steps[0].action, plan.steps[0].args['slot'], res.flip_back_scheduled))
    assert seen == [('drop_vertical', 1, False), ('drop_vertical', 2, False),
                    ('drop_vertical_last', 3, True)]
    f = logic.faces[0]
    assert (f.count, f.vertical, f.slots) == (0, False, [False] * 3)
    assert logic.flip_back_pending
    logic.flip_back_finished(True)
    assert not logic.flip_back_pending and f.health == 'ok'


def test_slot_order_follows_occupied_slots():
    logic = loaded(3, vertical=True)
    logic.faces[0].slots = [False, True, True]
    plan, _ = run(logic, 0, DROP, 1)
    assert plan.steps[0].args['slot'] == 2


def test_vertical_drop_counts():
    logic = loaded(3, vertical=True)
    assert 'tower' in refused(logic, 0, DROP, 2)


def test_flip_back_failure_marks_suspect():
    logic = loaded(1, vertical=True)
    run(logic, 0, DROP, 1)
    logic.flip_back_finished(False)
    assert logic.faces[0].health == 'suspect'


def test_flip_back_due():
    assert not flip_back_due((0, 0), (0.05, 0), 0.10)
    assert flip_back_due((0, 0), (0.06, 0.09), 0.10)
    assert not flip_back_due(None, (1, 1), 0.10)
    assert not flip_back_due((0, 0), None, 0.10)


def test_door_sequence():
    logic = loaded(3)
    run(logic, 0, FLIP)
    plan, res = run(logic, 0, DROP, 0)
    assert plan.steps[0].action == 'drop_posts' and res.count == 2
    f = logic.faces[0]
    assert (f.count, f.vertical, f.slots, logic.door) == (1, True, [False, False, True], 'posts_down')
    assert not res.flip_back_scheduled
    plan, res = run(logic, 0, FLIP)                     # -> horizontal, 1 box left
    assert plan.steps[0].action == 'flip_back' and res.count == 1
    plan, res = run(logic, 0, DROP)
    assert [s.action or s.drive for s in plan.steps] == [
        'door_lid_start', (0.03, 0.02), 'door_b', (-0.15, 0.0), 'door_c']
    assert (res.count, logic.door, logic.faces[0].count) == (1, 'done', 0)


def test_door_refusals():
    logic = loaded(3, vertical=True)
    logic.faces[0].slots = [True, False, True]
    assert 'slots 1 and 2' in refused(logic, 0, DROP, 0)
    logic.faces[0].slots = [True, True, True]
    run(logic, 0, DROP, 0)
    assert isinstance(logic.plan(0, FLIP), Plan)
    logic.busy.clear()
    logic.faces[0].slots, logic.faces[0].count = [True, True, False], 2
    assert refused(logic, 0, DROP, 0) == 'already built a door this match'


def test_door_lid_needs_one_box():
    logic = loaded(3)
    logic.door = 'posts_down'
    assert refused(logic, 0, DROP) == 'the door lid is 1 horizontal box'


def test_reset_and_unknown():
    logic = loaded(3)
    logic.mark_unknown()
    assert logic.load()['faces'][0]['health'] == 'suspect' and logic.faces[0].count == 3
    logic.reset()
    assert logic.faces[0].count == 0 and logic.faces[0].health == 'ok'


# ---------------------------------------------------------------- face 0 arms and sensors --

def make():
    t = [0.0]
    logic = FaceToolLogic(clock=lambda: t[0])
    return logic


def test_prepare_pick():
    logic = FaceToolLogic()
    plan, res = run(logic, 0, PREPARE_PICK, spot_height=3, spot=(0, 'P1'), pose=(1, 1, 0))
    assert plan.steps[0].action == 'prepare_pick_pump' and res.count == 3
    assert logic.arms_deployed
    _, res = run(logic, 0, PREPARE_PICK)
    assert res.count == 255
    assert refused(logic, 1, PREPARE_PICK) == 'only face 0 has arms'
    assert refused(loaded(3), 0, PREPARE_PICK) == 'face full'
    assert refused(loaded(2, vertical=True), 0, PREPARE_PICK) == 'face is flipped vertical, drop all boxes first'


def test_pick_after_prepare_and_count_sources():
    logic = FaceToolLogic()
    run(logic, 0, PREPARE_PICK, pose=(0, 0, 0))
    plan, res = run(logic, 0, PICK, spot_height=2, spot=(4, 'P2'), pose=(0.2, 0, 0))
    assert [s.action for s in plan.steps] == ['pick_pump']
    assert res.count == 2 and logic.faces[0].uncertain and 'unverified' in res.message
    assert res.commands == [{'cmd': 'EXPECT_HOLD'}]
    # sensor count wins, no uncertainty
    logic.reset()
    _, res = run(logic, 0, PICK, 1, held=3)
    assert res.count == 3 and not logic.faces[0].uncertain
    # nothing known: free slots
    logic.reset()
    _, res = run(logic, 0, PICK, spot_height=255)
    assert res.count == 3 and logic.faces[0].uncertain


def test_arm_watch_retract_after_pick_and_abandon():
    logic = FaceToolLogic()
    run(logic, 0, PREPARE_PICK, pose=(1.0, 1.0, 0.0), spot=(0, 'P1'))
    assert not logic.arm_watch((1.0, 1.0, 0.0))
    assert not logic.arm_watch((1.2, 1.0, 0.0))             # the straight dock moves forward
    assert logic.arm_watch((0.89, 1.0, 0.0))                # backing away: abandoned
    assert logic.arm_watch((1.0, 1.11, 0.0))                # sideways: abandoned
    logic2 = FaceToolLogic()
    run(logic2, 0, PREPARE_PICK, pose=(1.0, 1.0, 0.0), spot=(0, 'P1'))
    run(logic2, 0, PICK, spot_height=3, spot=(0, 'P1'), pose=(1.2, 1.0, 0.0))
    assert not logic2.arm_watch((1.21, 1.0, 0.0))
    assert logic2.arm_watch((1.17, 1.0, 0.0))
    assert logic2.arms_retracted(True) == [{'cmd': 'PICKED', 'spot': 0}]
    assert not logic2.arms_deployed and not logic2.arm_watch((0, 0, 0))
    assert logic.arms_retracted(True) == []                 # abandoned: no PICKED


def test_load_events_and_sensor_corrections():
    logic = make()
    run(logic, 0, PICK, spot_height=3, spot=(0, 'P1'), pose=(0, 0, 0))
    logic.hold_started(3)
    assert logic.faces[0].count == 3 and not logic.faces[0].uncertain
    logic.held_count_changed(2)
    logic.hold_lost()
    ev = logic.load()['events']
    assert [(e['seq'], e['kind'], e['count'], e['spot']) for e in ev] == [
        (1, 'box_lost', 1, 'P1'), (2, 'box_lost', 2, 'P1')]
    assert logic.faces[0].count == 0 and set(ev[0]) == {'seq', 'kind', 'face', 'count', 'spot', 't'}


def test_box_reappeared_restores_count_only_for_the_picked_spot():
    logic = make()
    logic.set_load({'face0': 1})
    run(logic, 0, PICK, 2, spot=(4, 'P2'), pose=(0, 0, 0))
    logic.box_reappeared(7)
    assert logic.faces[0].count == 3 and not logic.events
    logic.box_reappeared(4)
    assert logic.faces[0].count == 1
    assert logic.events[-1]['kind'] == 'pick_failed' and logic.events[-1]['count'] == 2


def test_drop_events_and_released_command():
    logic = loaded(3)
    plan, res = run(logic, 0, DROP)
    assert res.commands == [{'cmd': 'RELEASED', 'count': 3}]
    logic.drop_confirmed(3)
    logic.drop_failed()
    assert [(e['kind'], e['count']) for e in logic.events] == [('drop_confirmed', 3), ('drop_failed', 3)]


def test_events_keep_last_20():
    logic = make()
    for _ in range(25):
        logic.drop_confirmed(1)
    ev = logic.load()['events']
    assert len(ev) == 20 and ev[0]['seq'] == 6 and ev[-1]['seq'] == 25
