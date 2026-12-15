"""Our own belief about pick-stack occupancy and drop-zone fill state.

Never reads ground truth. Three layered signals, most recent direct
observation wins, otherwise a time-decayed prior:
  1. camera (ArUco) sighting of a stack - exact true count, highest trust.
  2. our own PICK result at a stack we were standing at - ground truth at
     that moment, for that stack only.
  3. absent either of the above: a decaying prior starting from the known
     full capacity (a public game rule, not a cheat), decaying faster for
     stacks nearer the opponent's side (they're statistically more likely to
     have gone there first) and slower for our own side - this is what makes
     "steal enemy stacks when there's value in it, play safe late" fall out
     of a single utility score instead of a hardcoded match-phase rule.

Drop zones are different: we filled them ourselves, so our own fill count is
ground truth, not belief - just bookkeeping from our own DROP results. The
opponent's own zones are the opposite: we have zero ground truth there, only
whatever the camera happens to see in passing (e.g. heading for P9/P10 can
reveal BC1 or B1-B5 nearby) - that's enough to avoid driving into a box
they've already dropped (collision, and a disqualification risk), without
needing to understand their fill strategy.
"""

import math

from table_sim.field import StackSpec

# SpotState / FreeBox state values (robot_hw_interfaces)
BOX_1, BOX_3, S_EMPTY = 3, 5, 1


class StackBelief:
    def __init__(self, field, team, params=None):
        self.field = field
        self.team = team
        p = dict(params or {})
        self.decay_own = float(p.get('decay_own_per_s', 0.002))
        self.decay_center = float(p.get('decay_center_per_s', 0.01))
        self.decay_enemy = float(p.get('decay_enemy_per_s', 0.02))

        cap = float(field.boxes_per_stack)
        self._count = {s.name: (0.0 if s.steal_zone else cap) for s in field.stacks}   # enemy piles: camera only
        self._last_seen = {s.name: 0.0 for s in field.stacks}
        self._fresh = {s.name: False for s in field.stacks}   # True until the prior starts decaying

        self._zone_count = {z.name: 0 for z in field.zones if z.team == team}
        self._steal_of = {s.steal_zone: s.name for s in field.stacks if s.steal_zone}
        # Opponent's own zones: camera-only, no prior (no decay - unlike
        # stacks, a zone's box count only ever goes up, and we have no basis
        # to guess when/whether that happens without having seen it).
        self._enemy_zone = {z.name: 0 for z in field.zones if z.team != team}
        # Real pose (x, y, th) of where our own first drop into a zone
        # actually landed - self-knowledge (we know our own pose and which
        # face we used), not ground truth about the opponent. Used for the
        # costmap obstacle instead of the zone's idealized preset centre,
        # so Nav2 avoids where the pile really is, not just "somewhere in
        # this 0.4x0.2m zone" - same reasoning as table_sim/world.py's own
        # pile_pose for rendering/collision.
        self._zone_pose = {}
        # Boxes lying on the floor that the sensor node reports (lost / pushed over / put down): a dynamic
        # StackSpec each, named fb<id>, counted in _count like a stack.
        self.dyn = {}
        self.steal_meas = {}           # steal pile name -> {x, y, yaw, age_s} measured by the sensor node (docking pose)

    # ------------------------------------------------------------- updates
    def on_camera(self, cam, t):
        """cam: {name: true_count} from Observation.cam, or None."""
        if not cam:
            return
        for name, count in cam.items():
            if name in self._count:
                self._count[name] = float(count)
                self._last_seen[name] = t
                self._fresh[name] = True
            elif name in self._enemy_zone:
                self._enemy_zone[name] = int(count)

    def _set(self, name, n, t):
        self._count[name], self._last_seen[name], self._fresh[name] = float(n), t, True

    def on_spot_state(self, name, state, age_s, t):
        """Sensor node spot state (VL53, seen `age_s` ago): BOX_n -> n, EMPTY -> 0, UNSEEN / PENDING /
        PICKED: no information. Only a sighting newer than what we know (camera, our own pick) counts.
        True if the stack just became empty."""
        if name not in self._count or age_s < 0 or t - age_s <= self._last_seen[name]:
            return False
        if BOX_1 <= state <= BOX_3:
            self._set(name, state - 2, t - age_s)
        elif state == S_EMPTY:
            was = self._count[name]
            self._set(name, 0, t - age_s)
            return was >= 0.5
        return False

    def on_spot_emptied(self, name, t):
        """SPOT_EMPTIED: seen full, then empty without our pick - the opponent took it."""
        if name in self._count:
            was = self._count[name]
            self._set(name, 0, t)
            return was >= 0.5
        return False

    def on_free_boxes(self, boxes, t):
        """Free boxes from the sensor node. Boxes in the opponent's drop zones set the steal piles' counts
        (the list is complete: a pile not in it is empty); other lying boxes become dynamic pick targets.
        Returns the names that just became empty."""
        zeroed, steal_seen, live = [], set(), set()
        opp_steal = [s for s in self.field.stacks if s.steal_zone and self.field.zone(s.steal_zone).team != self.team]
        for b in boxes:
            if not BOX_1 <= b['state'] <= BOX_3:
                continue                         # standing / count unknown: not picked
            n = b['state'] - 2
            if b['in_opponent_zone']:
                st = min(opp_steal, key=lambda s: math.hypot(s.x - b['x'], s.y - b['y']), default=None)
                zs = self.field.zone(st.steal_zone) if st is not None else None
                if st is not None and math.hypot(zs.x - b['x'], zs.y - b['y']) < 0.35:
                    self._set(st.name, n, t)
                    self.steal_meas[st.name] = {'x': b['x'], 'y': b['y'], 'yaw': b['yaw'], 'age_s': b.get('age_s', 0.0)}
                    steal_seen.add(st.name)
                continue
            name = f"fb{b['id']}"
            spec = self.dyn.get(name)
            if spec is None:
                spec = self.dyn[name] = StackSpec(name, b['x'], b['y'], self.field.box_length,
                                                  self.field.box_width, b['yaw'], [], 'center', f"F{b['id']}")
                self._set(name, n, t)
            spec.x, spec.y, spec.th = b['x'], b['y'], b['yaw']
            self._set(name, n, t)
            live.add(name)
        for st in opp_steal:
            if st.name not in steal_seen:
                if self._count[st.name] >= 0.5:
                    zeroed.append(st.name)
                self._set(st.name, 0, t)
        for name in self.dyn:
            if name not in live and self._count[name] > 0:
                self._set(name, 0, t)
                zeroed.append(name)
        return zeroed

    def free_candidates(self, t, exclude=()):
        """[(name, x, y, believed count)] of the lying boxes still believed there."""
        out = []
        for name, s in self.dyn.items():
            c = int(round(self.believed_count(s, t)))
            if name not in exclude and c >= 1:
                out.append((name, s.x, s.y, c))
        return out

    def on_pick_result(self, stack_name, success, count, t):
        if stack_name not in self._count:
            return
        if not success and stack_name in self._steal_of.values():
            self._count[stack_name], self._last_seen[stack_name], self._fresh[stack_name] = 0.0, t, True   # nothing there
            return
        if not success:
            # Not in reach etc - no information about the stack's actual
            # contents, so don't touch the belief (previously this zeroed
            # it out, wrongly marking a merely-misaligned stack as empty).
            return
        # count == 0 on a successful (in-reach) pick is itself ground
        # truth that the stack is empty NOW - previously this only ever
        # subtracted (count - 0 = no change), so a stale belief (still
        # showing full) was never corrected and next_pick kept retrying
        # the same already-empty stack forever.
        self._count[stack_name] = 0.0 if count == 0 else max(0.0, self._count[stack_name] - count)
        self._last_seen[stack_name] = t
        self._fresh[stack_name] = True

    def on_drop_result(self, zone_name, success, count, pose=None):
        if success and zone_name in self._zone_count:
            self._zone_count[zone_name] += count
            st = self._steal_of.get(zone_name)
            if st is not None:                    # our own pile is a pickable 'stack' (drop-and-repick)
                self._count[st] = float(self._zone_count[zone_name])
                self._fresh[st] = True
                self._last_seen[st] = 0.0
            if pose is not None and zone_name not in self._zone_pose:
                self._zone_pose[zone_name] = pose

    def on_zone_emptied(self, zone_name, count):
        """We picked our own pile back up (drop-and-repick)."""
        if zone_name in self._zone_count:
            self._zone_count[zone_name] = max(0, self._zone_count[zone_name] - count)
            st = self._steal_of.get(zone_name)
            if st is not None:
                self._count[st] = float(self._zone_count[zone_name])
            if self._zone_count[zone_name] == 0:
                self._zone_pose.pop(zone_name, None)

    def zone_pose(self, zone_name):
        return self._zone_pose.get(zone_name)

    # --------------------------------------------------------------- query
    def _decay_rate(self, side):
        if side == 'center':
            return self.decay_center
        return self.decay_own if side == self.team else self.decay_enemy

    def confidence(self, stack, t):
        """How much to trust the current believed_count, in [0, 1] - 1.0
        right after a direct (camera or pick-result) observation, decaying
        the longer it's been since. Used to decide when a pick is "risky"
        enough to warrant a camera check before committing to it."""
        dt = t if not self._fresh[stack.name] else max(0.0, t - self._last_seen[stack.name])
        return math.exp(-self._decay_rate(stack.side) * dt)

    def believed_count(self, stack, t):
        raw = self._count[stack.name]
        if raw <= 0:
            return 0.0
        return raw * self.confidence(stack, t)

    def zone_counts(self):
        return dict(self._zone_count)

    def enemy_occupied_zones(self):
        """Opponent zones we've actually seen boxes in via camera - treated
        as obstacles (collision/disqualification avoidance), not targets."""
        return [z for z in self.field.zones
                if z.name in self._enemy_zone and self._enemy_zone[z.name] > 0]
