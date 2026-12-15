"""Distance to the opponent-castle polygon (no ROS imports).

The castle keep-out strips stay in the global costmap from keepout_from_s on, all the time. A steal pick
(S_B3/S_B4/S_B5) docks INSIDE that polygon; core.py backs the robot out along the dock axis until its
centre is steal_backout_clear_m outside it (`StrategyCore._steal_backout_len`), so the global planner
can plan from where the robot ends up.
"""
import math


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    u = 0.0 if L < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + u * dx), py - (ay + u * dy))


def dist_outside_polygon(x, y, poly):
    """0 if (x, y) is inside the polygon (or the polygon is empty), else the distance to its border."""
    pts = [(float(a), float(b)) for a, b in poly]
    if len(pts) < 3:
        return 0.0
    inside = False
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    if inside:
        return 0.0
    return min(_seg_dist(x, y, *a, *b) for a, b in zip(pts, pts[1:] + pts[:1]))
