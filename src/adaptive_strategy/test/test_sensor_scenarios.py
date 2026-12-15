"""Phase D, pure-function check: a door load of 2 on face 0 goes to towers, else to a wall."""
import os

from adaptive_strategy.core import Observation, StrategyCore
from table_sim.field import Field
from table_sim.headless import load_params

PARAMS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'strategy.yaml')


def test_door_load_of_two_builds_towers_else_discard_else_short_pile():
    field = Field(None)
    b = StrategyCore(field, 'yellow', load_params(PARAMS))
    b.pose = (0.5, 1.0, 0.0)
    name = {z.label: z.name for z in field.zones}
    for z in field.team_zones('yellow'):
        if z.label not in ('Y5', 'YC3', 'YC4'):
            b.belief._zone_count[z.name] = 3 if z.shape == 'rect' else 1
    b.belief._count = {k: 0.0 for k in b.belief._count}
    obs = Observation(t=60.0, active=True, time_left=25.0, pose=b.pose, ranges=None, angle_min=0, angle_inc=0,
                      lidar_yaw=0, cam=None, tool_busy=False, result=None)
    b.faces[0] = 2
    kind, z = b._decide(obs)
    assert (kind, z.label) == ('drop', 'YC3')            # two circles free: a tower each
    b.belief._zone_count[name['YC3']] = 1
    z = b._short_door_load(0)                            # YC4 only (Y2 + Y4 built): a partial tower, the leftover box re-plans
    assert z.label == 'YC4'
    b.belief._zone_count[name['YC4']] = 1
    b.belief._zone_count[name['Y2']] = 0
    z = b._short_door_load(0)                            # no circle left, nothing left to fetch, other faces empty
    assert b._door_label_of(z) and b._drop_face == 0     # a short pile in the door zone instead of the door
    b.belief._count[next(iter(b.belief._count))] = 3.0   # a stack of 3 is believed available
    z = b._short_door_load(0)
    assert b._discard and z.label in ('Y3', 'Y4')        # discard next to a built wall, then fetch it
    b._discard = False
    b.faces[1] = 3                                       # boxes on another face: no 2-box pile, usual logic
    b.belief._count = {k: 0.0 for k in b.belief._count}
    assert b._short_door_load(0) is None
