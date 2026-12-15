"""Drop rules as data -> a `guard(state, action) -> bool` for plan_state.apply.

strategy.yaml `drop_rules:` entries (labels written for yellow, Y/YC; mapped
to B/BC for blue):
  {zone: Y1, then_immediately: Y3}        # if Y1 is the FIRST drop, next must be Y3, no pick between
  {zone: YC1, requires_dropped: [Y1, Y3], requires_picked: [P1]}
  {zone: YC2, requires_any_dropped: [YC1, YC4]}   # at least one of these first (towers swept from an end)
  {stack: P3, requires_picked: [P5]}     # never pick P3 while P5 still has boxes (it crowds P3's approach)
  {pin_to_flip_face: [P1, P2]}           # these stacks feed towers: pick them onto the flip face
  {door_only_in: [Y5]}                   # door posts (vertical boxes in a rect zone) only here:
                                          # the lid needs an un-flip, which only works inside the castle
  {first_drop_in: [Y1, Y2]}              # the match's first drop must be one of these
  {tower_start: {P1: YC1, P2: YC4}}       # a standing flip-face load picked from this stack makes its
                                          # first tower drop at that circle (swept from its end, Max)
  {zone: YC2, closes: Y3}                # Y3 must not be dropped once YC2 holds a box (its drop would hit it);
                                          # YC2 itself needs no Y3 first - Y3 is just given up if YC2 goes first
  {zone: Y5, last: true, only_face_loaded: true}
                                          # last drop of the match; nothing but 'home' after it;
                                          # entered with only the dropping face loaded (36 cm corridor)
No ROS imports.
"""


def build_guard(model, rules):
    prefix = model.zone_label[0][0]

    def zi(label):
        lab = prefix + label[1:] if label[0] in 'YB' else label
        return model.zone_label.index(lab)

    labels = {s.label: i for i, s in enumerate(model.stacks)}
    seq, req, last, alone, first_ok, door_ok, pinned = [], [], [], [], set(), set(), set()
    tower_start = {}        # stack index -> zone index of the first tower of a load picked from it
    tower_sweep = False     # every other standing load is swept from an end of the free circles too
    closes = []             # (wall zone, circle zone): the wall may not be dropped once the circle holds a box
    any_req = []            # (zone, {zones}): at least one of them dropped first
    pick_req = []           # (stack index, {stack indices that must be gone first})
    late_req = []           # (zone, {zones}, s per missing zone): needed first unless there is no time left to build them
    for r in rules or []:
        if 'requires_dropped_unless_late' in r:
            late_req.append((zi(r['zone']), {zi(x) for x in r['requires_dropped_unless_late']},
                             float(r.get('wall_time_s', 12.0))))
            continue
        if 'stack' in r:
            pick_req.append((labels[r['stack']], {labels[x] for x in r.get('requires_picked', [])}))
            continue
        if 'pin_to_flip_face' in r:
            pinned |= {labels[x] for x in r['pin_to_flip_face']}
            continue
        if 'door_only_in' in r:
            door_ok |= {zi(x) for x in r['door_only_in']}
            continue
        if r.get('tower_sweep'):
            tower_sweep = True
            continue
        if 'tower_start' in r:
            tower_start.update({labels[k]: zi(v) for k, v in r['tower_start'].items()})
            continue
        if 'first_drop_in' in r:
            first_ok |= {zi(x) for x in r['first_drop_in']}
            continue
        z = zi(r['zone'])
        if 'then_immediately' in r:
            seq.append((z, zi(r['then_immediately'])))
        if 'requires_dropped' in r or 'requires_picked' in r:
            req.append((z, {zi(x) for x in r.get('requires_dropped', [])},
                        {labels[x] for x in r.get('requires_picked', [])}))
        if 'closes' in r:
            closes.append((zi(r['closes']), z))
        if 'requires_any_dropped' in r:
            any_req.append((z, {zi(x) for x in r['requires_any_dropped']}))
        if r.get('last'):
            last.append(z)
        if r.get('only_face_loaded'):
            alone.append(z)

    flip_face = model.flip_face
    # Circles that need a flip-face-pinned stack picked first: standing boxes on the flip face
    # block that pick, so for them such a circle is not a tower option (plan_state._unflip_ok).
    model.circle_needs_flip_pick = {z: need_p & pinned for z, _nd, need_p in req if need_p & pinned}
    # unlock rules as data for the planner's potential (planner._unlockable): zone -> (zones that must be
    # dropped, stacks that must be gone) and zone -> {zones, one of which must be dropped first}
    model.zone_reqs = {z: (nd, np_) for z, nd, np_ in req}
    model.zone_any_reqs = {z: need for z, need in any_req}

    def guard(s, a):
        kind = a[0]
        d = s.dropped
        # a door in progress (posts down, lid not yet) is atomic: flip, then lid
        if s.door_zone >= 0 and not s.door_used:
            if not (kind in ('flip', 'home') or (kind == 'drop' and a[1] == s.door_zone and a[2] == flip_face)):
                return False
        # a pending forced follow-up drop: only that drop (or a flip) is allowed
        for first, nxt in seq:
            if d and d[0] == first and nxt not in d:
                if not (kind in ('flip', 'home') or (kind == 'drop' and a[1] == nxt)):
                    return False
        # after a `last` zone only 'home' remains
        if any(z in d for z in last) and kind != 'home' and not (kind == 'pick' and a[1] in model.regrip):
            # ...except finishing a door built in that zone (posts down, lid to go)
            if not (s.door_zone in last and not s.door_used
                    and (kind == 'flip' or (kind == 'drop' and a[1] == s.door_zone))):
                return False
        if kind == 'pick' and a[1] in pinned and a[2] != flip_face:
            return False
        if kind == 'pick':
            for si, need in pick_req:
                # gone = picked by us or emptied by the opponent
                if a[1] == si and any(s.stacks[i] > 0 for i in need):
                    return False
        if kind == 'drop':
            z = a[1]
            if first_ok and not d and z not in first_ok:
                return False
            if (tower_start and a[2] == flip_face and s.tsrc in tower_start
                    and model.zones[z].shape == 'circle'):
                # swept from the end the load's stack is at, never back over a standing box:
                # first tower at that end, then only further along the sweep
                st = tower_start[s.tsrc]
                if s.tlast < 0:
                    if z != st:
                        return False
                else:
                    sgn = 1 if int(model.zone_label[st][-1]) == 1 else -1
                    # the next circle along the sweep that is still free (built ones are skipped)
                    nums = {int(model.zone_label[i][-1]): i for i in range(len(model.zones))
                            if model.zones[i].shape == 'circle'}
                    k = int(model.zone_label[s.tlast][-1]) + sgn
                    while k in nums and s.zbox[nums[k]] > 0:
                        k += sgn
                    if nums.get(k) != z:
                        return False
            elif (tower_sweep and a[2] == flip_face and s.vert[flip_face]
                  and model.zones[z].shape == 'circle'):
                # any other standing load (Max, 2026-12-15): swept from an end of the free circles, never back
                # over a standing box - first tower at the lowest or highest free circle, then the next free
                # one on the side that still has free circles
                nums = {int(model.zone_label[i][-1]): i for i in range(len(model.zones))
                        if model.zones[i].shape == 'circle'}
                free = sorted(n for n, i in nums.items() if s.zbox[i] == 0)
                c = int(model.zone_label[z][-1])
                if c in free:
                    if s.tlast < 0:
                        if c not in (free[0], free[-1]):
                            return False
                    else:
                        prev = int(model.zone_label[s.tlast][-1])
                        up = [n for n in free if n > prev]
                        down = [n for n in free if n < prev]
                        if up and down:
                            return False            # free circles on both sides: not swept from an end
                        if c != (up[0] if up else (down[-1] if down else c)):
                            return False
            if z in alone and sum(s.faces) != s.faces[a[2]]:
                return False
            if door_ok and s.vert[a[2]] and model.zones[z].shape == 'rect' and z not in door_ok:
                return False
            for wall, circ in closes:
                if z == wall and s.zbox[circ] > 0:
                    return False
            for zone, need in any_req:
                if z == zone and not (need & set(d)):
                    return False
            for zone, need, per in late_req:
                # waived only when the missing walls no longer fit in the time left (Max, 2026-12-15)
                miss = need - set(d)
                if z == zone and miss and model.duration - s.t >= per * len(miss):
                    return False
            for zone, need_d, need_p in req:
                # `requires_picked`: the stack is gone, whoever took it (us or the opponent)
                gone = {i for i in need_p if i in s.picked or s.stacks[i] <= 0}
                if z == zone and not (need_d <= set(d) and need_p <= gone):
                    return False
        return True

    return guard
