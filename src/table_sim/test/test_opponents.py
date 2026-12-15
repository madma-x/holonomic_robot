import os

import yaml

from table_sim.field import Field
from table_sim.opponents import (ANY_POOL, ScriptedOpponent, opponent_kwargs,
                                 resolve_seed)
from table_sim.world import World

CFG = os.path.join(os.path.dirname(__file__), '..', 'config')


def make(behavior, seed, noise):
    field = Field(os.path.join(CFG, 'field_2027.yaml'))
    with open(os.path.join(CFG, 'sim.yaml')) as fh:
        cfg = yaml.safe_load(fh)
    w = World(field, cfg, team_us='yellow', seed=seed)
    return ScriptedOpponent(w, behavior, True, seed=seed, order_noise=noise)


def names(o):
    return [s.name for s in o.order]


def test_same_seed_same_order():
    assert names(make('mirror', 5, 0.3)) == names(make('mirror', 5, 0.3))


def test_different_seeds_differ():
    orders = {tuple(names(make('mirror', s, 0.3))) for s in range(10)}
    assert len(orders) > 1


def test_zero_noise_is_old_order():
    base = {tuple(names(make('mirror', s, 0.0))) for s in range(5)}
    assert len(base) == 1


def test_any_picks_valid_and_is_seeded():
    seen = set()
    for s in range(30):
        o = make('any', s, 0.0)
        assert o.behavior in ANY_POOL
        assert o.behavior == make('any', s, 0.0).behavior
        seen.add(o.behavior)
    assert len(seen) > 1


def test_seed_resolution_and_kwargs():
    assert resolve_seed(7) == 7
    assert resolve_seed(-1) >= 0
    cfg = {'speed_scale': 1.0, 'speed_scale_range': [0.85, 1.1], 'start_delay_s': [0, 1.5],
           'order_noise': 0.3}
    a, b = opponent_kwargs(cfg, 3), opponent_kwargs(cfg, 3)
    assert a == b and 0.85 <= a['speed_scale'] <= 1.1 and 0 <= a['start_delay'] <= 1.5
    assert opponent_kwargs({'speed_scale': 0.9}, 3)['speed_scale'] == 0.9
