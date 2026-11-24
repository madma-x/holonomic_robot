"""Path tracking and pile clearance in a recorded match (match.json from bag2frames). No ROS.

For every frame: the loaded robot outline (hexagon + the stack held on each loaded face) against
every pile we built and every full pick stack, the robot centre's distance from the path the
controller was following (/debug/controller_plan), and the look-ahead distance (/debug/lookahead_point).

Reports
  1. near misses: clearance below --warn (default 2 cm) to an object that is NOT the current
     pick/drop target (contact with the target while docking is intended), one line per episode;
  2. path tracking vs speed and look-ahead: how far off the path the robot runs, binned.

  python3 -m table_sim.track_check replays/rviz_x/match.json --field config/field_2027.yaml --sim config/sim.yaml
"""
import argparse
import json
import math

import numpy as np
import yaml

from .field import Field
from .geometry import polygon_from_truncated_triangle, rect_poly, sat_mtv, truncated_triangle_apothem


def _seg_dist(p, a, b):
    ab = b - a
    den = float(ab @ ab)
    t = 0.0 if den < 1e-12 else min(1.0, max(0.0, float((p - a) @ ab) / den))
    return float(np.linalg.norm(p - (a + t * ab)))


def poly_clearance(P, Q):
    """Distance between two convex polygons (0 if they overlap; negative = overlap depth)."""
    P, Q = np.asarray(P, float), np.asarray(Q, float)
    m = sat_mtv(P, Q)
    if m is not None:
        return -float(m[1])
    best = math.inf
    for A, B in ((P, Q), (Q, P)):
        for p in A:
            for i in range(len(B)):
                best = min(best, _seg_dist(p, B[i], B[(i + 1) % len(B)]))
    return best


def path_offset(xy, path):
    if not path or len(path) < 2:
        return None
    p = np.asarray(xy, float)
    pts = np.asarray(path, float)
    return min(_seg_dist(p, pts[i], pts[i + 1]) for i in range(len(pts) - 1))


class Robot:
    def __init__(self, sim_cfg, field):
        r = sim_cfg['robot']
        self.fa = [math.radians(a) for a in r.get('face_angles_deg', [0, 120, 240])]
        self.body0 = polygon_from_truncated_triangle(r['face_long_m'], r['face_short_m'], self.fa)
        self.r_in = truncated_triangle_apothem(r['face_long_m'], r['face_short_m'])
        self.bw, self.bl = field.box_width, field.box_length

    def outline(self, x, y, th, faces, vertical=None, slots=None):
        """[(name, polygon)]: the body and each loaded face's boxes - a lying stack as one
        box_length block, standing boxes one per occupied slot (as world.py; without slot data in
        older recordings, the full 3-slot width)."""
        c, s = math.cos(th), math.sin(th)
        out = [('body', [(x + c * a - s * b, y + s * a + c * b) for a, b in self.body0])]
        for f, n in enumerate(faces):
            if n <= 0:
                continue
            a = th + self.fa[f]
            nx, ny = math.cos(a), math.sin(a)
            off = self.r_in + self.bw / 2 + 0.003
            cx, cy = x + nx * off, y + ny * off
            if vertical and vertical[f] and slots and any(slots[f]):
                for k, occ in enumerate(slots[f]):
                    if occ:
                        out.append((f'face{f}s{k}', rect_poly(cx - ny * (k - 1) * self.bw, cy + nx * (k - 1) * self.bw,
                                                              self.bw, self.bw, a + math.pi / 2)))
            else:
                wide = 3 * self.bw if (vertical and vertical[f]) else self.bl
                out.append((f'face{f}', rect_poly(cx, cy, wide, self.bw, a + math.pi / 2)))
        return out


def obstacles(fr, field):
    """[(label, polygon)] of the piles in zones (where they really lie) and the full pick stacks."""
    zones = {z.name: z for z in field.zones}
    out = []
    for name, pose in (fr.get('pile_poses') or {}).items():
        z = zones.get(name)
        if z is not None and (fr.get('zones') or {}).get(name, 1):
            out.append((z.label, field.pile_poly(z, pose)))
    stacks = {s.name: s for s in field.stacks}
    for name, n in (fr.get('stacks') or {}).items():
        st = stacks.get(name)
        if st is not None and n and not getattr(st, 'steal_zone', ''):   # S_ stacks = zone piles above
            out.append((st.label, np.asarray(st.poly)))
    return out


def _target_labels(target, field):
    """The labels that are the docking target: a re-pick stack (S_Y5) is the pile in its zone."""
    if not target:
        return set()
    labs = {target}
    st = next((s for s in field.stacks if s.label == target), None)
    sz = getattr(st, 'steal_zone', '') if st is not None else ''
    if sz:
        z = next((z for z in field.zones if sz in (z.name, z.label)), None)
        labs.add(z.label if z is not None else sz)
    return labs


def analyse(frames, field, robot, warn=0.02):
    near, rows = [], []
    for fr in frames:
        x, y, th, faces = fr['robots']['us'][:4]
        target, stage = fr.get('target'), fr.get('stage')
        vert, slots = (fr.get('us_vert') or [None, None])[:2]
        polys = robot.outline(x, y, th, faces, vert, slots)
        tl = _target_labels(target, field)
        ll = _target_labels(fr.get('_last_target'), field)
        for lab, ob in obstacles(fr, field):
            if lab in tl and stage in ('final', 'verify'):
                continue                                   # docking at it: contact intended
            if lab in ll and (fr.get('us_state') == 'backout' or target is None):
                continue                                   # leaving what we just docked at
            d = min(poly_clearance(pg, ob) for _, pg in polys)
            if d < warn:
                part = min(polys, key=lambda np_: poly_clearance(np_[1], ob))[0]
                near.append((fr['t'], lab, part, d, fr))
        off = path_offset((x, y), fr.get('ctrl_plan'))
        la = fr.get('lookahead')
        la_d = math.hypot(la[0] - x, la[1] - y) if la else None
        v = fr.get('speed')
        if off is not None and v is not None:
            rows.append((fr['t'], v, off, la_d, fr.get('nav_mode'), fr.get('target')))
    return near, rows


def _episodes(near, gap=0.35):
    eps = []
    for t, lab, part, d, fr in near:
        if eps and eps[-1]['lab'] == lab and t - eps[-1]['t1'] <= gap:
            e = eps[-1]
            e['t1'] = t
            if d < e['d']:
                e.update(d=d, part=part, fr=fr)
        else:
            eps.append({'t0': t, 't1': t, 'lab': lab, 'part': part, 'd': d, 'fr': fr})
    return eps


def report(near, rows, warn):
    print(f'== near misses (clearance < {warn * 100:.0f} cm, not the docking target) ==')
    eps = _episodes(near)
    if not eps:
        print('  none')
    for e in eps:
        fr = e['fr']
        x, y, th, faces = fr['robots']['us'][:4]
        off = path_offset((x, y), fr.get('ctrl_plan'))
        la = fr.get('lookahead')
        la_d = math.hypot(la[0] - x, la[1] - y) if la else None
        print(f"  {e['t0']:5.1f}-{e['t1']:5.1f} s  {e['lab']:>6}  {e['part']:<6} "
              f"{'HIT ' if e['d'] < 0 else ''}{e['d'] * 100:+5.1f} cm  speed {fr.get('speed') or 0:.2f} m/s  "
              f"off path {'-' if off is None else f'{off * 100:.1f} cm'}  look-ahead "
              f"{'-' if la_d is None else f'{la_d:.2f} m'}  {fr.get('nav_mode')} -> {fr.get('target')} "
              f"({fr.get('stage')}, {fr.get('us_state')})  faces {faces}")
    print('\n== path tracking (robot centre to the followed path) ==')
    if not rows:
        print('  no /debug/controller_plan in this recording')
        return
    arr = np.array([(v, off, -1.0 if la is None else la) for _, v, off, la, _, _ in rows])

    def table(col, edges, name, unit):
        print(f'  by {name}:')
        for lo, hi in zip(edges[:-1], edges[1:]):
            sel = (arr[:, col] >= lo) & (arr[:, col] < hi)
            if sel.sum() == 0:
                continue
            o = arr[sel, 1] * 100
            print(f'    {lo:4.2f}-{hi:4.2f} {unit}: n={sel.sum():4d}  mean {o.mean():4.1f} cm  '
                  f'p95 {np.percentile(o, 95):4.1f} cm  max {o.max():4.1f} cm')
    table(0, [0.0, 0.2, 0.4, 0.6, 0.8, 1.01], 'speed', 'm/s')
    if (arr[:, 2] >= 0).any():
        table(2, [0.0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0], 'look-ahead distance', 'm  ')
    worst = sorted(rows, key=lambda r: -r[2])[:8]
    print('  worst frames:')
    for t, v, off, la, mode, tgt in worst:
        print(f'    {t:5.1f} s  off {off * 100:4.1f} cm  speed {v:.2f}  look-ahead '
              f"{'-' if la is None else f'{la:.2f}'}  {mode} -> {tgt}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('match', help='match.json from bag2frames')
    ap.add_argument('--field', required=True)
    ap.add_argument('--sim', required=True)
    ap.add_argument('--warn', type=float, default=0.02, help='near-miss clearance threshold (m)')
    a = ap.parse_args(argv)
    field = Field(a.field)
    with open(a.sim) as fh:
        robot = Robot(yaml.safe_load(fh), field)
    with open(a.match) as fh:
        frames = json.load(fh)['frames']
    last = None
    for fr in frames:                       # remember what we just docked at, for the back-out after it
        if fr.get('target'):
            last = fr['target']
        fr['_last_target'] = last
    near, rows = analyse(frames, field, robot, a.warn)
    report(near, rows, a.warn)


if __name__ == '__main__':
    main()
