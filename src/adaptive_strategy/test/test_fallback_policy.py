"""Loose-box filter (pure functions)."""
from adaptive_strategy.fallback_policy import choose_free_box, free_box_worth


def test_free_box_worth():
    assert free_box_worth(0.3, 2) and free_box_worth(0.4, 3)
    assert not free_box_worth(0.5, 3)
    assert not free_box_worth(0.2, 1) and free_box_worth(0.1, 1)
    assert not free_box_worth(0.0, 0)


def test_choose_free_box_filters_by_detour():
    cands = [('a', 1.0, 0.5, 1), ('b', 1.0, 0.0, 2)]
    # going from (0,0) to (2,0): b is on the line, a is a 1-box detour of ~0.24 m
    assert choose_free_box(cands, (0, 0), (2, 0), 2.5) == 'b'
    assert choose_free_box(cands[:1], (0, 0), (2, 0), 2.5) is None
    assert choose_free_box([('c', 1.0, 1.0, 3)], (0, 0), (2, 0), 2.5) is None   # detour 0.83


def test_nothing_else_single_box_far_away_is_worth():
    # a single box 2 m away: old rule refuses, "nothing else left to pick" accepts it (Max 2026-12-15)
    assert not free_box_worth(1.5, 1)
    assert free_box_worth(1.5, 1, nothing_else=True)
    assert not free_box_worth(1.5, 0, nothing_else=True)
    far = [('far', 2.8, 1.8, 1)]
    assert choose_free_box(far, (0, 0), (1, 0), 2.5) is None                      # other picks left: old rule
    assert choose_free_box(far, (0, 0), (1, 0), 2.5, nothing_else=True) == 'far'  # ignores max_dist and detour
    assert choose_free_box(far, (0, 0), None, 2.5, nothing_else=True) == 'far'
    near_far = [('far', 2.8, 1.8, 1), ('near', 0.5, 0.3, 1)]
    assert choose_free_box(near_far, (0, 0), None, 2.5, nothing_else=True) == 'near'   # no next target: nearest
