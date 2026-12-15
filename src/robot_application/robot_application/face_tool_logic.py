"""FaceToolLogic: the real /face_tool contract, with no ROS.

Holds what each face carries (count, vertical, vertical slots, door stage, health)
and turns a goal (face, mode, count) into a refusal or a plan: engine actions
(and, for the door lid, two drives) plus how the load changes when they succeed.
Messages follow the simulator (table_sim/world.py request_action).

    plan = logic.plan(face, mode, count)       # Refusal | Plan
    ... run plan.steps ...
    result = logic.complete(plan, ok, reason, message, pose=pose, held=held)

Face 0 pick with arms (docs/face0_pick_and_load_plan.md): PREPARE_PICK deploys the arms at
the approach point, PICK switches the pumps on, `arm_watch(pose)` tells when the arms
must retract (after the pick, or when the robot leaves the approach point), and the sensor
node's events correct the load. Commands for the sensor node come back as dicts.
"""

from dataclasses import dataclass, field
import math
from typing import Callable, Optional
import time

PICK, DROP, FLIP, DROP_FLOOR, PREPARE_PICK = 0, 1, 2, 3, 4
MAX_EVENTS = 20
UNKNOWN_HELD = 15
FLIP_FACE = 0
CAPACITY = 3
HW_REASONS = ('hardware', 'blocked')        # engine reasons that count against a face's health
SUSPECT_AFTER = 2                           # hardware failures in a row


@dataclass
class Refusal:
    message: str


@dataclass
class Step:
    """One engine action, or (drive set) a straight move (forward, lateral) in face 0's frame."""
    phase: str
    action: str = ''
    args: dict = field(default_factory=dict)
    drive: Optional[tuple] = None


@dataclass
class Plan:
    face: int
    kind: str           # prepare_pick | pick | drop | drop_vertical | drop_vertical_last | door_posts | door_lid | flip | flip_back
    steps: list
    boxes: int = 0      # boxes picked / dropped / flipped
    slot: int = -1      # vertical slot dropped (0..2)
    spot: Optional[tuple] = None    # (index, label) of the pick spot nearest face 0, if known
    prepare: bool = False           # a pick that has to deploy the arms first


@dataclass
class Result:
    success: bool
    count: int
    message: str
    flip_back_scheduled: bool = False
    commands: list = field(default_factory=list)   # for /sensors/command


@dataclass
class Face:
    count: int = 0
    vertical: bool = False
    slots: list = field(default_factory=lambda: [False] * CAPACITY)
    health: str = 'ok'              # ok | suspect
    uncertain: bool = False         # count not confirmed by the sensor node
    hw_fails: int = 0


class FaceToolLogic:
    def __init__(self, n_faces=3, door_forward=0.03, door_lateral=0.02, door_back_out=0.15,
                 holding_face=0, retract_after_m=0.03, abandon_move_m=0.10,
                 clock: Callable[[], float] = time.monotonic):
        self.n_faces = n_faces
        self.holding_face = holding_face
        self.retract_after_m = retract_after_m
        self.abandon_move_m = abandon_move_m
        self.clock = clock
        self._seq = 0
        self.door_drive = (door_forward, door_lateral)
        self.door_back_out = door_back_out
        self.reset()

    def reset(self):
        """Nothing held, everything healthy (SETUP, or the engine reset to stow)."""
        self.faces = [Face() for _ in range(self.n_faces)]
        self.door = 'none'          # none | posts_down | done
        self.busy = set()
        self.flip_back_pending = False
        self.events = []
        self.arms_deployed = False
        self.approach_pose = None       # (x, y, yaw) where the arms were deployed
        self.pick_pose = None           # where the last face-0 pick succeeded (arms still out)
        self.pick_spot = None           # (index, label) of that pick
        self.pick_before = 0            # face 0 count before it
        self.last_drop = 0

    # ------------------------------------------------------------ state --

    def set_load(self, counts: dict):
        """Hand-loaded test setup, {"face0": 3, ...}: horizontal boxes, healthy."""
        for key, n in counts.items():
            f = self.faces[int(str(key).replace('face', ''))]
            f.count, f.vertical, f.slots = max(0, min(CAPACITY, int(n))), False, [False] * CAPACITY
            f.health, f.hw_fails, f.uncertain = 'ok', 0, False

    def mark_unknown(self):
        """Safety cut: counts are kept but nobody can trust them."""
        for f in self.faces:
            f.health = 'suspect'

    def load(self) -> dict:
        return {'door': self.door, 'flip_back_pending': self.flip_back_pending,
                'faces': [{'face': i, 'count': f.count, 'vertical': f.vertical, 'slots': list(f.slots),
                           'health': f.health, 'busy': i in self.busy, 'uncertain': f.uncertain}
                          for i, f in enumerate(self.faces)],
                'events': [dict(e) for e in self.events]}

    def _event(self, kind, face, count, spot=''):
        self._seq += 1
        self.events.append({'seq': self._seq, 'kind': kind, 'face': face, 'count': int(count),
                            'spot': spot, 't': float(self.clock())})
        del self.events[:-MAX_EVENTS]

    @staticmethod
    def next_slot(f: Face) -> Optional[int]:
        """Lowest-index occupied vertical slot (same rule as the strategy's _next_slot)."""
        return next((s for s, occupied in enumerate(f.slots) if occupied), None)

    # ------------------------------------------------------------- plan --

    def plan(self, face: int, mode: int, count: int = 0, spot_height: int = 255, spot=None):
        """A Plan (face marked busy until complete()), or a Refusal.

        spot_height: boxes the sensor node sees at the spot (255 unknown); spot: (index, label).
        """
        if face < 0 or face >= self.n_faces:
            return Refusal('bad face')
        if mode not in (PICK, DROP, FLIP, DROP_FLOOR, PREPARE_PICK):
            return Refusal('bad mode')
        if face in self.busy:
            return Refusal('tool busy')
        f = self.faces[face]
        if mode == FLIP:
            plan = self._flip(face, f)
        elif mode == PICK:
            plan = self._pick(face, f, count, spot_height, spot)
        elif mode == PREPARE_PICK:
            plan = self._prepare(face, f, spot_height, spot)
        else:
            plan = self._drop(face, f, count, mode)
        if isinstance(plan, Plan):
            self.busy.add(face)
        return plan

    def _prepare(self, face, f, spot_height, spot):
        if face != FLIP_FACE:
            return Refusal('only face 0 has arms')
        if f.vertical:
            return Refusal('face is flipped vertical, drop all boxes first')
        if f.count >= CAPACITY:
            return Refusal('face full')
        return Plan(face, 'prepare_pick', [Step('preparing', 'prepare_pick_pump')],
                    boxes=spot_height, spot=spot)

    def _pick(self, face, f, count, spot_height=255, spot=None):
        if f.vertical:
            return Refusal('face is flipped vertical, drop all boxes first')
        free = CAPACITY - f.count
        if free == 0:
            return Refusal('face full')
        if face != 0:
            return Plan(face, 'pick', [Step('engaging', 'pick_side', {'face': f'face{face}'})],
                        boxes=min(count, free) if count > 0 else free)
        steps = [Step('engaging', 'pick_pump')]
        if not self.arms_deployed:      # sim contract / old scenarios: no PREPARE_PICK first
            steps.insert(0, Step('preparing', 'prepare_pick_pump'))
        guess = count if count > 0 else (spot_height if 0 < spot_height <= CAPACITY else free)
        return Plan(face, 'pick', steps, boxes=min(guess, free), spot=spot,
                    prepare=not self.arms_deployed)

    def _drop(self, face, f, count, mode):
        if f.count == 0:
            return Refusal('face empty')
        if mode == DROP_FLOOR and f.vertical:
            return Refusal('face is flipped vertical, only horizontal stacks go on the floor')
        if f.vertical:
            return self._drop_vertical(face, f, count)
        if face == FLIP_FACE and self.door == 'posts_down' and mode == DROP:
            return self._door_lid(face, f)
        step = (Step('releasing', 'drop_pump') if face == 0
                else Step('releasing', 'drop_side', {'face': f'face{face}'}))
        return Plan(face, 'drop', [step], boxes=f.count)

    def _drop_vertical(self, face, f, count):
        if face != FLIP_FACE:
            return Refusal('only face 0 can flip')
        if count == 0:                                   # the door's 2 posts
            if self.door != 'none':
                return Refusal('already built a door this match')
            if not (f.slots[0] and f.slots[1]):
                return Refusal('door posts need vertical boxes in slots 1 and 2')
            return Plan(face, 'door_posts', [Step('releasing', 'drop_posts')], boxes=2)
        if count != 1:
            return Refusal('a vertical drop is 1 box (tower) or 0 (door posts)')
        slot = self.next_slot(f)
        last = sum(f.slots) == 1
        action = 'drop_vertical_last' if last else 'drop_vertical'
        return Plan(face, action, [Step('releasing', action, {'slot': slot + 1})], boxes=1, slot=slot)

    def _door_lid(self, face, f):
        if f.count != 1:
            return Refusal('the door lid is 1 horizontal box')
        fw, lat = self.door_drive
        return Plan(face, 'door_lid', [
            Step('arms_out', 'door_lid_start'),
            Step('driving', drive=(fw, lat)),
            Step('lowering', 'door_b'),
            Step('backing_out', drive=(-self.door_back_out, 0.0)),
            Step('arms_in', 'door_c')], boxes=1)

    def _flip(self, face, f):
        if face != FLIP_FACE:
            return Refusal('only face 0 can flip')
        if f.count == 0:
            return Refusal('face empty')
        if f.vertical:
            return Plan(face, 'flip_back', [Step('flipping', 'flip_back')], boxes=f.count)
        return Plan(face, 'flip', [Step('flipping', 'flip')], boxes=f.count)

    # --------------------------------------------------------- complete --

    def complete(self, plan: Plan, ok: bool, reason: str = '', message: str = '',
                 pose=None, held=None) -> Result:
        """Apply the outcome of a plan to the load and build the /face_tool result.

        pose: robot (x, y, yaw) now; held: the sensor node's held count (UNKNOWN_HELD or None = unknown).
        """
        self.busy.discard(plan.face)
        f = self.faces[plan.face]
        if plan.kind == 'pick' and plan.prepare and plan.face == 0:
            self.arms_deployed, self.approach_pose = True, pose     # even a failed pick: arms may be out
        if not ok:
            return self._failed(plan, f, reason, message)
        f.hw_fails = 0
        scheduled = False
        if plan.kind == 'prepare_pick':
            self.arms_deployed, self.approach_pose, self.pick_pose = True, pose, None
            self.pick_spot = plan.spot
            return Result(True, plan.boxes, 'arms deployed')
        if plan.kind == 'pick':
            n, commands = plan.boxes, []
            if plan.face == 0:
                sensor = held is not None and 0 < held <= CAPACITY
                n = min(held, CAPACITY - f.count) if sensor else plan.boxes
                self.pick_before = f.count
                self.pick_pose, self.pick_spot = pose, plan.spot
                f.uncertain = not sensor
                commands = [{'cmd': 'EXPECT_HOLD'}]
            f.count += n
            note = ' (unverified)' if plan.face == 0 and f.uncertain else ''
            return Result(True, n, f'picked {n}{note}', commands=commands)
        if plan.kind == 'flip':
            f.vertical, f.slots = True, [i < f.count for i in range(CAPACITY)]
            return Result(True, f.count, 'flipped vertical')
        if plan.kind == 'flip_back':
            f.vertical, f.slots = False, [False] * CAPACITY
            return Result(True, f.count, 'flipped horizontal (elevated)')
        if plan.kind == 'drop':
            f.count = 0
        elif plan.kind == 'door_lid':
            f.count, self.door = 0, 'done'
        else:                                            # vertical drops
            for s in ([0, 1] if plan.kind == 'door_posts' else [plan.slot]):
                f.slots[s] = False
            f.count -= plan.boxes
            if plan.kind == 'door_posts':
                self.door = 'posts_down'
            if f.count == 0:                             # like the sim: horizontal again at once
                f.vertical, f.slots = False, [False] * CAPACITY
                scheduled = self.flip_back_pending = True
        if plan.face == self.holding_face:
            self.last_drop = plan.boxes
            f.uncertain = False
        return Result(True, plan.boxes, f'dropped {plan.boxes}', scheduled,
                      [{'cmd': 'RELEASED', 'count': plan.boxes}] if plan.face == self.holding_face else [])

    def _failed(self, plan, f, reason, message):
        if plan.kind == 'pick' and reason == 'empty':
            return Result(True, 0, 'stack empty')
        if reason in HW_REASONS:
            f.hw_fails += 1
            if f.hw_fails >= SUSPECT_AFTER:
                f.health = 'suspect'
        return Result(False, 0, message or reason or 'action failed')

    def flip_back_finished(self, ok: bool):
        """The background flip_back ended; a failure makes face 0 suspect."""
        self.flip_back_pending = False
        if not ok:
            self.faces[FLIP_FACE].health = 'suspect'

    # ------------------------------------------------------------- arms --

    def arm_watch(self, pose) -> bool:
        """True when the arms must retract now, given the robot pose (x, y, yaw).

        After a pick: robot moved `retract_after_m` from the pick pose. Before it (abandoned
        prepare): moved `abandon_move_m` from the approach pose in any way but straight
        ahead (the straight dock itself moves forward by the pre-pose distance).
        """
        if not self.arms_deployed or pose is None:
            return False
        if self.pick_pose is not None:
            return math.hypot(pose[0] - self.pick_pose[0], pose[1] - self.pick_pose[1]) >= self.retract_after_m
        a = self.approach_pose
        if a is None:
            return False
        dx, dy = pose[0] - a[0], pose[1] - a[1]
        fwd = max(0.0, dx * math.cos(a[2]) + dy * math.sin(a[2]))
        side = math.hypot(dx - fwd * math.cos(a[2]), dy - fwd * math.sin(a[2]))
        return side >= self.abandon_move_m

    def arms_retracted(self, ok: bool) -> list:
        """The retract_arms action ended. Returns the commands for the sensor node (PICKED)."""
        commands = []
        if self.pick_pose is not None and self.pick_spot is not None:
            commands = [{'cmd': 'PICKED', 'spot': int(self.pick_spot[0])}]
        self.arms_deployed, self.approach_pose, self.pick_pose = False, None, None
        if not ok:
            self.faces[FLIP_FACE].health = 'suspect'
        return commands

    # ----------------------------------------------------- sensor events --

    def _holder(self) -> Face:
        return self.faces[self.holding_face]

    def _label(self) -> str:
        return self.pick_spot[1] if self.pick_spot else ''

    def hold_started(self, held):
        f = self._holder()
        if held is not None and 0 < held <= CAPACITY:
            f.count, f.uncertain = held, False

    def held_count_changed(self, n):
        f = self._holder()
        if n is None or n > CAPACITY:
            return
        if n < f.count:
            self._event('box_lost', self.holding_face, f.count - n, self._label())
        f.count, f.uncertain = n, False

    def hold_lost(self):
        f = self._holder()
        if f.count > 0:
            self._event('box_lost', self.holding_face, f.count, self._label())
        f.count, f.uncertain = 0, False

    def box_reappeared(self, spot):
        if self.pick_spot is None or int(spot) != self.pick_spot[0] or self.holding_face != FLIP_FACE:
            return
        f = self.faces[FLIP_FACE]
        self._event('pick_failed', FLIP_FACE, f.count - self.pick_before, self.pick_spot[1])
        f.count, f.uncertain = self.pick_before, False

    def drop_confirmed(self, height):
        self._event('drop_confirmed', self.holding_face, height)

    def drop_failed(self):
        self._event('drop_failed', self.holding_face, self.last_drop)


def flip_back_due(origin, pos, min_dist_m: float) -> bool:
    """The robot has moved far enough from where the last vertical box was dropped."""
    return (origin is not None and pos is not None
            and math.hypot(pos[0] - origin[0], pos[1] - origin[1]) >= min_dist_m)
