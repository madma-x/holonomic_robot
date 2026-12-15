"""Pure decision functions (no ROS, no state): the loose-box filter.

Owner's rules (2026-11-28). Only sensor / camera data goes in; nothing is invented here.
"""
import math

def free_box_worth(detour_m, count, detour_max=0.4, min_count=2, single_detour_max=0.15, nothing_else=False):
    """A loose box (or lying pile) is picked on the way only when the detour is small AND it is worth
    it: `min_count` boxes or more within `detour_max`; a single box only below `single_detour_max`.
    `nothing_else` (no stack / steal pile left to pick, Max 2026-12-15): any box is worth it, whatever
    the distance (it lets the robot go and steal from the enemy drop zones)."""
    if count < 1:
        return False
    if nothing_else:
        return True
    if detour_m > detour_max:
        return False
    return count >= min_count or detour_m < single_detour_max


def detour(pose_xy, box_xy, next_xy):
    """Extra distance to visit `box_xy` on the way to `next_xy` (None: nothing else to do -> 0)."""
    if next_xy is None:
        return 0.0
    return (math.hypot(box_xy[0] - pose_xy[0], box_xy[1] - pose_xy[1])
            + math.hypot(box_xy[0] - next_xy[0], box_xy[1] - next_xy[1])
            - math.hypot(next_xy[0] - pose_xy[0], next_xy[1] - pose_xy[1]))


def choose_free_box(cands, pose_xy, next_xy, max_dist, detour_max=0.4, min_count=2, single_detour_max=0.15,
                    nothing_else=False):
    """cands: [(key, x, y, count)]. The worthwhile one with the smallest detour (within `max_dist` of us).
    `nothing_else`: `max_dist` and the detour limits are ignored; the nearest box wins (smallest detour
    to `next_xy`, or the distance from us when there is no next target)."""
    best, best_d = None, 1e9
    for key, x, y, c in cands:
        dist = math.hypot(x - pose_xy[0], y - pose_xy[1])
        if dist > max_dist and not nothing_else:
            continue
        d = detour(pose_xy, (x, y), next_xy)
        if nothing_else and next_xy is None:
            d = dist
        if free_box_worth(d, c, detour_max, min_count, single_detour_max, nothing_else) and d < best_d:
            best, best_d = key, d
    return best
