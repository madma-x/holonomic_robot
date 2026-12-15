# Face 0 pick with arms, sensor node, lost boxes: plan

Status: **draft for Max to validate (2026-11-28)**. It now follows Max's sensor-node
interface spec (STM32 + 3 × VL53L8CX on CAN). Nothing built yet. Remaining questions
are marked **Q** and collected at the end.

## 1. What changes

| Topic | Now (Max, 2026-11-28) |
|---|---|
| Face 0 pick | At the approach point: the elevator carrying the 2 arms goes to its maximum and the arms deploy. The robot moves forward, and the arms slide on top of the pile and press it down, so the suction does not push the pile. Pumps on. Arms retract during the back-out |
| Pump elevator | Its default position is pick height, the lowest. It only rises to flip the stack. No raise after a pick (to confirm with real boxes) |
| Boxes and obstacles on the table | Reported by the sensor node: pick-spot states (height, measured pose), free boxes anywhere, obstacles. **The strategy never invents a box or an obstacle**; it uses what the sensors and the camera report |
| Boxes held on face 0 | The sensor node's holding detection: held count (once calibrated), hold lost, count changed. A pick that failed shows up as `BOX_REAPPEARED` at the spot |
| Drops | The sensor node checks each drop: `DROP_CONFIRMED` (height) or `DROP_FAILED` |
| Dead face | Not handled: the faces are reliable enough |
| Lost or unpicked box | The strategy adapts |
| Door load below 3 | Towers if possible, otherwise a wall of 2 boxes, then find another stack of 3 for the door |

## 2. Face 0 pick sequence

| # | Where | Step | Owner |
|---|---|---|---|
| 0 | Driving to the stack | The spot state (`BOX_1..3`, `EMPTY`) and its measured pose come from the sensor node, seen from a distance | Sensor node → strategy |
| 1 | Approach point (about 20 cm before the stack) | `elevator2` → `max`, both arms → `press`. The pump elevator is already at pick height | `PREPARE_PICK` goal |
| 2 | Approach → dock | Straight forward move to the dock pose computed from the **measured** spot pose. The arms slide on the pile and press it | Strategy (`FollowPath`) |
| 3 | Dock | Pumps on, wait for the settle time, then send `EXPECT_HOLD` | `PICK` goal |
| 4 | Back-out | The arms retract once the robot has moved 0.03 m. `PICKED` for that spot is sent | Server, automatic |
| 5 | After ≥ 30 cm and 1 s | If the sensor node sees a box at the spot again (`BOX_REAPPEARED`), the pick failed: the load is corrected | Sensor node → server → strategy |

**Abandoned pick:** if the robot leaves the approach point without a `PICK`, the server
retracts the arms after 0.10 m.

**Skipping without docking:** a spot `EMPTY`, or a stack the node reports differently from
what face 0 can take, is skipped without docking.

**Elevator rest position:**
- **Poses:** `face0.elevator: stow` takes the `pick` angle.
- **Picks:** `pick_pump` no longer moves the pump elevator.
- **Drops:** they end back at pick height.
- **Flips:** `flip` and `flip_back` go through `flip_clear`, and `flip_back` ends at pick height.

### Actions and poses

- **Poses:** `face0.elevator2: max`, and `face0.door_arm_left/right: press`.
- **`prepare_pick_pump`:** in parallel, `elevator2` → `max` and both arms → `press`. Event
  `ready_to_dock`. On failure: `retract_arms`.
- **`pick_pump`:** pumps on in parallel, event `clear_to_move`. On failure: `release_pumps`.
- **`retract_arms`:** both arms → `stow`, then `elevator2` → `stow`.

### `/face_tool` contract

- **`PREPARE_PICK = 4`:** new mode, face 0 only. Its result `count` is the spot height the
  sensor node reports (255 = unknown).
- **`PICK` result:** the count is the node's held count when it is calibrated. Otherwise it
  is the spot height before the pick, marked unverified. A later `BOX_REAPPEARED` corrects
  it through `/robot/load`.
- **Which spot:** the server finds the spot nearest the robot's face 0 (within 0.4 m)
  for `PICKED`. The interface stays the same.
- **Sim:** `PREPARE_PICK` is a timed step, so the strategy plays the same sequence.

## 3. Sensor node bridge (`sensor_can_bridge`, new)

`can_node` stays the only owner of `can0` (1 Mbit/s). It already publishes received
frames on `/can_rx` and sends `/can_tx` frames (`can_interface/CanFrame`). Two changes:
- **Forwarding:** it forwards the sensor node's ID range (parameter, default `0x180-0x1CF`)
  on `/can_rx/sensors` (deep queue).
- **Sending without safety:** it sends the sensor IDs (`0x100-0x102`) even when safety is
  off, because only motor frames are gated.

`sensor_can_bridge` (Python) decodes and encodes through these topics. The codec is a
ROS-free module, with unit tests built from the spec's tables.

### From the node to ROS

| CAN | ROS | Used by |
|---|---|---|
| `0x180` heartbeat | `/sensors/status` (JSON, latched): seq, counts, `sensor_ok`, flags, held, cpu, link age | GUI, recorder, everyone checks `NO_POSE` |
| `0x1C0+n` obstacles | `/sensors/obstacles` (full list per heartbeat), and a `PointCloud2` ring per disc for the Nav2 costmaps, inflated away from the robot | Nav2 costmaps |
| `0x1A0+k` spot state | `/sensors/spots` (all 10: state, x, y, yaw, age, reappeared) | Strategy, `face_tool_node` |
| `0x1B0+n` free boxes | `/sensors/free_boxes` (id, in the opponent's zone, state, x, y, yaw, age) | Strategy |
| `0x181` events | `/sensors/events` (event, arg, seq, stamp) | `face_tool_node`, strategy, recorder |

New messages go in `robot_hw_interfaces`: `SensorObstacle(Array)`, `SpotState(Array)`,
`FreeBox(Array)`, `SensorEvent`.

When `NO_POSE` is set, or the heartbeat stops for 0.5 s, the bridge marks spots, free
boxes and obstacles stale. The strategy and the costmap ignore them.

### From ROS to the node

| CAN | Source | Rate |
|---|---|---|
| `0x100` pose | TF `map → base_footprint`. `odom_seq` = 0 for now (Max: later) | 50 Hz |
| `0x101` mast | `/opponent/estimate` (position, measurement age, valid) | 15 Hz |
| `0x102` `SET_TEAM` then `RESET_TRACKS` | `game_state_manager` team, when the robot is armed (`/game/match_ready`) and at reset | On event |
| `0x102` `EXPECT_HOLD` / `RELEASED` | `face_tool_node`: after a face 0 pick, and at each drop (drop pose = robot pose + face offset, box count) | On event |
| `0x102` `PICKED` | `face_tool_node`, at the back-out | On event |
| `0x102` `SET_MODE` small robot | When `/game/phase` becomes `POST_MATCH` (85 s, when the small robots come out) | Once |
| `0x102` `SET_SPOT`, `FREE_BOX` | Later: camera checks | — |

The bridge exposes `~/command` (a JSON string topic) for bench tests. A mock node
(`sensor_node_sim`) speaks the same frames on `/can_rx/sensors` and `/can_tx`, in place of
`can_node` and the STM32. It fakes spots, holding and drop results, so everything runs
in the container.

### Spot index → our stack names

| Index | Spec name | Our stack | Label |
|---|---|---|---|
| 0 | `hi_1` | `Y_hi_1` | P1 |
| 1 | `hi_1_m` | `B_hi_1` | P9 |
| 2 | `hi_2` | `Y_hi_2` | P3 |
| 3 | `hi_2_m` | `B_hi_2` | P7 |
| 4 | `lo_1` | `Y_lo_1` | P2 |
| 5 | `lo_1_m` | `B_lo_1` | P10 |
| 6 | `lo_2` | `Y_lo_2` | P4 |
| 7 | `lo_2_m` | `B_lo_2` | P8 |
| 8 | `mid_hi` | `mid_hi` | P5 |
| 9 | `mid_lo` | `mid_lo` | P6 |

The mapping is matched by position in the bridge config, so a reordered spec only
needs a config change.

## 4. Load tracking in `face_tool_node`

| Sensor input | Effect on `/robot/load` |
|---|---|
| `HOLD_STARTED` (arg = held) | Face 0 count = held if known, else the spot height (unverified) |
| `HELD_COUNT_CHANGED` | Face 0 count = new count, `box_lost` event if it went down |
| `HOLD_LOST` (while `EXPECT_HOLD`) | Face 0 count = 0, `box_lost` event (all boxes) |
| `BOX_REAPPEARED` at the spot just picked | Face 0 count = 0 (pick failed), event `pick_failed` |
| `DROP_CONFIRMED` (height) | Drop confirmed: the zone's count is reported to the strategy |
| `DROP_FAILED` | Drop failed: event `drop_failed`. Boxes still held are seen by holding detection |

Faces 1 and 2 keep the gripper current check for the grab only: the grippers can only
tell all 3 or 0, so they are not used to detect a lost box while carrying (Max).
**Every face has a VL53L8CX (3D) and a GS2 (low ground).** The spec's holding detection
reports a single "gripper side". Until the spec gives a face index, the bridge reads it as
face 0 (parameter `holding_face`).

## 5. Strategy

1. **Inputs** (through `Observation`, `core.py` stays ROS-free): `/robot/load`, spot states,
   free boxes, sensor events. The headless sim produces the same data from `world.py`.
2. **Spots are ground truth** in `StackBelief`: `BOX_n` → n boxes, `EMPTY` → 0, `UNSEEN` and
   `PENDING` → keep the prior, `PICKED` → ours. `SPOT_EMPTIED` means the opponent took it.
   The camera stays a second source.
3. **Final approach** uses the measured spot pose when its `age` is small (under 2 s),
   otherwise the nominal spot.
4. **Free boxes** (sensor only, nothing invented). Lying boxes `BOX_1..3` in the opponent's zones set the
   steal piles' count (from the state) and their docking pose (measured pose, age < 2 s). Loose boxes elsewhere
   (dropped or lost by the opponent or by us) are picked opportunistically, on the way only, while other picks
   remain: detour at most `free_box_detour_m` (0.4) AND at least `free_box_min_count` (2) boxes; a single box
   only below `free_box_single_detour_m` (0.15). When nothing else is left to pick (no pick action in the plan:
   no stack or steal pile believed available) a single loose box is always worth it, at any distance: the
   robot is then free to go and steal from the enemy drop zones (Max, 2026-12-15). `STANDING` boxes are not
   picked. Pure filter: `fallback_policy.free_box_worth` / `choose_free_box` (`nothing_else=True`).
5. **Lost or unpicked boxes:** the load correction lowers the face count. Where the boxes
   went is not guessed: if they are still pickable, they appear as a free box or a spot
   state, and the existing pick choice may go for them.
6. **Re-plan** with the new counts. **Door load below 3 on face 0** (Max, 2026-11-28), in this order
   (`fallback_policy.door_fallback`):
   1. Towers: one box per free circle zone (YC1-YC4, the 4th included), under the YC drop-order and
      flip-in-castle rules. Tower drops are preferred whenever possible (Max, 2026-12-15: today the
      robot mostly builds 3 towers, and 4 circle zones exist).
   2. No tower possible and a fresh stack of 3 is believed available (stacks, steal piles, loose boxes):
      discard the short load at a discard dock (next to a built wall), then pick the 3-stack for the door.
   3. Otherwise (Max, 2026-12-15) the short load becomes a wall of 1 or 2 boxes in a free rect (wall) zone
      or goes to a discard zone, so face 0 is free to pick a fresh stack of 3 for the door. It is never put
      in the planned door zone while the door is possible (3 boxes for it on face 0 or a stack of 3, time
      left > `DOOR_MIN_TIME`, door zone free and door not used). When the door is not possible any more the
      door zone is a wall like any other. The planner chooses between tower, wall and discard by points
      (`PlannerBrain` guard + `planner.door_possible`). The rules brain keeps `door_fallback` as it was.

   What is built and what is still missing against these rules: the status section of §6 below.
7. **Failed drop:** retry once at the same zone if the boxes are still held, then re-plan.
8. **Our own constructions** are known from `DROP_CONFIRMED`, and the node ignores them as
   obstacles.

**Sim and headless:**
- **Sensor model:** `world.py` gets one that produces spot states (only seen inside a
  VL53 field of view and range), free boxes, holding and drop events.
- **Loss injection:** `pick_slip_prob`, `push_over_prob` and `transit_loss_prob` (default 0),
  plus scripted events for tests.
- **Same topics:** the sim publishes the same `/sensors/*` and `/robot/load`.

## 6. Phases

| Phase | Work | Validation |
|---|---|---|
| A. CAN codec and bridge | ROS-free codec for every frame in the spec, `sensor_can_bridge`, `sensor_node_sim` on `vcan0`, new messages | Unit tests from the spec tables, bridge and mock exchange frames on `vcan0` |
| B. Actuators and `/face_tool` | Elevator rest at pick height, new poses and actions, `PREPARE_PICK`, arm watchers, `EXPECT_HOLD`/`PICKED`/`RELEASED`, load from sensor events | Unit tests, one bench run with the mock node |
| C. Sim | `PREPARE_PICK` time, sensor model, loss injection, same topics | Headless match unchanged with losses at 0 |
| D. Strategy | Spots as ground truth, measured approach, free boxes as targets, load reconciliation, door policy | Headless scenarios: slip, pushed over, lost in transit, failed drop, door load of 2, opponent takes a spot. Then one RViz sim match |
| E. Table | Half-table scenarios with the new pick and the real sensor node. Calibrate holding detection | Max on the table |

### Phase A status (2026-11-28): done, built and tested in the container

- **Package** is `sensor_node_bridge` (not `sensor_can_bridge`): ROS-free `codec.py` (every frame of the spec, plus a `SensorState` aggregator), `bridge_node`, `sensor_node_sim` (mock of `can_node` + STM32 at topic level, no vcan), `launch/sensor_node_bridge.launch.py sim:=true|false`, spot mapping in `config/bridge.yaml`. Added to `full_system.launch.py`.
- **`can_node`**: ids `sensor_rx_id_min/max` (0x180-0x1CF) go to `/can_rx/sensors`; `/can_tx` ids `ungated_tx_id_min/max` (0x100-0x102) are sent while safety is off. Builds; not run on a real `can0`.
- **Messages** in `robot_hw_interfaces`: `SensorStatus`, `SensorObstacle(Array)`, `SpotState(Array)`, `FreeBox(Array)`, `SensorEvent`. `FaceTool.action` has `PREPARE_PICK=4` (sim behaviour not changed yet).
- **Bench command** `/sensors/command` (JSON, e.g. `{"cmd": "PICKED", "spot": 3}`); mock test hook `/sensors_sim/inject`.
- **`holding_face`** parameter (default 0) is only documentation: `SensorStatus` keeps `holding`; the face is known by `face_tool_node`.
- **Free box removal**: on `FREE_BOX_REMOVED`, or absent from 2 consecutive full refreshes (a refresh is complete when the ids received reach the heartbeat's free box count).
- **Recorder** logs `/sensors/status|events|spots|free_boxes|obstacles` only.

### Phase B status (2026-11-28): done, unit-tested and run once on the bench with the mock node

- **Actuators:** `face0.elevator` `stow` = `pick` = 150 (alias); drops, `flip_back` and `stow_face0` end at pick height (`drop_vertical*` end at `flip_clear`, the strategy's flip_back lowers it). New poses `elevator2: max`, `door_arm_*: press` (PLACEHOLDER = `out`). New actions `prepare_pick_pump`, `retract_arms`; `pick_pump` only switches the pumps on. `actuator_check` OK (20 actions).
- **`face_tool_logic.py`:** `PREPARE_PICK = 4`; a PICK without prior prepare runs `prepare_pick_pump` first (sim contract). Pick count = sensor held count (1-3), else goal count, else spot height, else free slots; `uncertain` otherwise. `arm_watch(pose)` retracts 0.03 m after the pick; an abandoned prepare retracts when the robot leaves the approach point **other than straight ahead** by 0.10 m (the straight dock itself moves 0.20 m forward, so a plain 0.10 m radius would retract the arms during the dock). Load dict has `events` (last 20) and per-face `uncertain`; sensor handlers `hold_started`, `held_count_changed`, `hold_lost`, `box_reappeared`, `drop_confirmed`, `drop_failed`.
- **`face_tool_node.py`:** subscribes `/sensors/spots|events|status`, sends `EXPECT_HOLD` (after a face-0 pick), `PICKED` (at retraction), `RELEASED` (pose = robot + apothem + 0.055 m along the face, yaw = heading + 90 deg). Param `sensors_enabled`.
- **Scenarios:** new goto key `stop_at_pre: true` (pick only, Nav2 leg ends at the approach point) so `prepare_pick_pump` runs there; the second goto uses `pre_dist: 0`. `retract_arms` after the back-out in `pick_pump_P5`, `door_y5`, `towers`.
- **Bench (mock sensor node):** PREPARE -> count 3, PICK -> 3 (unverified, mock held unknown), `EXPECT_HOLD`, TF moved 0.1 m -> `retract_arms` then `PICKED spot 0`, DROP -> `RELEASED` -> `DROP_CONFIRMED` -> `drop_confirmed` load event.

### Phase C and D status (2026-11-28): implemented, not validated in matches

- **Sim (C):** `PREPARE_PICK` (`tool.prepare_time`, count = stack height within 0.4 m of face 0, 255 none);
  sensor model in `world.py` (VL53 field per face, unseen spots keep their last state, PICKED after our
  pick, `SPOT_EMPTIED`), free boxes (floor piles + opponent-zone piles), loss injection
  (`pick_slip_prob`, `push_over_prob`, `transit_loss_prob`, `world.inject`), `sim_node` publishes
  `/sensors/spots|free_boxes|events` and `/robot/load` (on change + 2 Hz). A slipped pick reports the stack
  height (unverified) so the load correction is exercised.
- **Strategy (D):** `Observation.load/spots/free_boxes/sensor_events` (strategy_node and headless fill them);
  spots and `SPOT_EMPTIED` as ground truth in `StackBelief`; measured spot pose for the final approach
  (age < 2 s); lying boxes as dynamic pick targets (`fb<id>`); opponent-zone piles set the steal counts;
  `PREPARE_PICK` at the approach point of a face-0 pick; load reconciliation (lower count adopted after 0.4 s);
  failed drop retried once then the zone is banned 10 s; door load of 1-2 goes to towers, else a wall.
- **Simplified (at the time; `PlannerBrain` got free boxes and the door guard on 2026-12-15, see below):**
  the rule brain (`StrategyCore`) takes free boxes and the door policy; `PlannerBrain` only gets
  the belief updates (spots, steal counts), not free-box targets nor the door policy. Free boxes are reported
  anywhere (no field of view). Transit loss only on horizontal face 0. A short load closes its zone (nothing
  else fits next to a pile). Faces are only picked onto when empty (a partly loaded face cannot dock).
- **Known issue:** a box lost in transit can land beside a stack/in a dock and the dock leg to the lying box
  stalls (seen once); not fixed. Headless scenarios and before/after seeds were not run (owner's decision).

### Door fallback and free boxes status (2026-12-15): built, unit-tested, gaps open

**Built.**
- `adaptive_strategy/fallback_policy.py` holds the pure rules: `door_fallback`, `free_box_worth`,
  `detour` and `choose_free_box`. Tests: `test/test_fallback_policy.py`, `test/test_sensor_scenarios.py`.
- `StrategyCore` (the rules brain): `_short_door_load` applies `door_fallback`, `_discard_zone` finds a
  discard dock and `_free_box_on_the_way` applies the free-box filter.
- `PlannerBrain` (the default brain on the robot):
  - The search already chooses between towers and a discard by itself.
  - The guard only refuses a short flat load of the door face in the door zone while `planner.door_possible`
    holds; walls of 1-2 boxes elsewhere and discards are free.
  - `_loose_box` swaps in a free box as the plan's next target when it is worth the detour; with no pick left in
    the plan it takes any loose box if pick + drop + home still fit (`_loose_box_fits`).
  - The plan potential (`planner._unlockable_circles`) only counts a free circle whose drop rules are met or
    can still be met in the time left (see "Tower potential" below).
- Parameters in `strategy.yaml`: `free_box_detour_m` 0.4, `free_box_min_count` 2,
  `free_box_single_detour_m` 0.15 and `free_box_max_m` 2.5 (`short_pile_late_s` removed).
- `adaptive_strategy` tests: 42 pass, 4 fail as before this work (`test_random_walks`, `test_rules_guard`,
  `test_regrip_model`, and `test_parked_at_home_replans_and_switches_away` on some runs).
- RViz sim matches (yellow vs `mirror`), 2026-12-15, one per fix round: 38, 47, 44, 65, then **83 vs 42**
  (4 walls, YC1 -> YC2 -> YC3 towers, a stolen S_B5 pile used for the door in Y5, parked).

**Gaps against the rules.**

1. **All 4 towers are not preferred: DONE (2026-12-15).**
   - *Planner:* `tower_partial_cost` 1.0 -> 0.0 (no penalty on tower drops; default also 0 in `plan_state.py` and
     `planner_brain.py`) and `plan_pot_tower_w` 0.7 -> 1.0 (every free circle, YC4 too, counts fully in the beam
     ranking). `_order_towers` needs no change: its sweep sort (`d * zone number`) and the permutation search are
     generic over any run of circle drops, YC4 included. Tests: `test_tower_preferred_with_flip_face_load`,
     `test_plan_reaches_four_towers` in `test/test_plan_state.py`.
   - *Rules brain:* `_short_door_load` now picks, among all free circles, one whose rule is met first (YC1: Y1 + Y3
     built, YC4: Y2 + Y4 built), then the `drop_sequence` order. `drop_sequence` already lists YC4 (order 8, after
     Y2 and Y4) and `excluded_drop_zones` is empty, so the ordinary drops do reach YC4; the sequence was not changed.
2. **Towers are all or nothing: DONE (2026-12-15).** `door_fallback` returns TOWERS as soon as `free_towers >= 1`;
   the leftover box goes through the fallback again with `n_short` = 1 on the next re-plan (a standing face is
   then handled by the ordinary circle drop). Test: `test_fallback_policy.py` (2 boxes, 1 free circle -> TOWERS).
3. **A stack of 3 exists but no discard dock is usable: DONE (2026-12-15).** The planner now lets the short
   load go to a wall of 1-2 boxes in a free non-door rect zone (guard change above); the door zone stays
   reserved only while `door_possible`. Test: `test_short_flip_face_load_guard` in `test/test_plan_state.py`.
4. **A last single box is ignored: DONE (2026-12-15).** `free_box_worth` / `choose_free_box` got `nothing_else`
   (any single box, no `free_box_max_m`, no detour limit). `PlannerBrain._loose_box` uses it when the plan has
   no pick left, also when it has no pick, drop or discard action at all, and without the 25 s cut-off.
   Time check `_loose_box_fits`: drive to the box + pick (overhead, engage, per box) + drive to the nearest own
   zone + drop (overhead, drop time) + drive home + `home_replan_margin_s`, from the model's travel times; if it
   does not fit the box is skipped for 5 s. A free box still goes only onto an empty, horizontal face.
   Tests: `test_fallback_policy.py`, `test_bans.py::test_loose_box_nothing_else_far_single`.
5. **A rule nobody asked for: DONE (2026-12-15).** `short_pile_late_s` is removed from code and
   `strategy.yaml`; "door not possible" (`planner.door_possible`) replaces the fixed 20 s.
6. **The short pile in Y5 has never run.** The SHORT_PILE branch drops in the door zone (normally Y5,
   built from inside the castle) through the final-zone code. That path has never been executed.
7. **The rules brain's tower fallback ignores the YC drop rules: not fixed.** The rules brain's own target
   choice (`_short_door_load`) is no longer used, only `PlannerBrain` decides.
8. **Tower potential counted locked circles: DONE (2026-12-15).** The plan potential (beam ranking only)
   counted every free circle. `planner._unlockable_circles` now counts a circle only if the zones it needs
   are dropped or still empty, the stacks it needs are picked by us or still on the table (a stack the opponent
   emptied can no longer feed it, e.g. P2 gone -> no YC4), and the missing drops / picks fit in the time left
   (`TOWER_TIME` each). YC2 / YC3 also need a neighbouring circle built or buildable. The rule tables come from
   `rules.build_guard` (`model.zone_reqs`, `model.zone_any_reqs`). Test:
   `test_potential_counts_only_unlockable_circles`. One difference from the guard: the guard accepts a stack
   emptied by the opponent as "gone", the potential does not count that tower.

### Fixes from the RViz sim matches (2026-12-15)

Rules from Max, found by watching the matches. Default brain (`PlannerBrain`) unless stated.

- **Tower start by stack.** A load picked from P1 starts its towers at YC1 and runs YC1 -> YC2 -> YC3; a
  load from P2 starts at YC4 and runs YC4 -> YC3 -> YC2 (mirrored for blue). Rule
  `{tower_start: {P1: YC1, P2: YC4}}` in `strategy.yaml`; `PlanState` carries `tsrc` (the load's stack) and
  `tlast` (its last tower). Seen: a P1 load started at YC4.
- **Box order at a tower.** The flip reset the sweep, so the robot fell back to the source stack's order and
  dropped the YC1-start box at YC4; the standing boxes then blocked the back-out. The sweep now follows the
  zone actually used (from YC4 left box first, from YC1 right box first). Every tower drop logs
  `tower drop <zone>: slot N ..., sweep ...`; `_clear_slot` logs when its fallback overrides the sweep.
- **YC2 and YC3 after Y1 and Y3.** Rule `requires_dropped_unless_late: [Y1, Y3]` (`wall_time_s` 12): waived
  only when the missing walls no longer fit in the time left. Seen: YC3/YC2 standing first, then the robot
  could not reach Y1 for the rest of the match. A `{zone: YC2, closes: Y3}` rule (YC2 without Y3, then Y3
  closed) was tried the same day and replaced by this one; `closes:` stays available in `rules.py`.
- **Door zone kept free for any short face-0 load,** flat or standing, while the door is possible. Seen: one
  standing leftover box went flat into Y5 with 30 s left.
- **No "impossible" ban on our own drop zones.** It killed every rule chain built on the zone
  (Y1 -> Y3 -> YC1). A stuck drop with nobody near (our costmap / piles) gets a short timed ban
  (`drop_stuck_ban_s` 5 s): the plan does something else, then comes back to it. A stuck drop with the
  opponent close gets no ban at all (the opponent blocks any path anyway): replan and retry. A stuck pick
  still bans the stack while the load and piles stay the same.
- **Steal ban is a real game rule** (no picking from the opponent's zones while any P1-P10 holds boxes):
  kept. New: when stealing is blocked only by stacks not seen recently, the robot goes to look at them
  (`_maybe_look_steal`, reusing the door scouting), also from home. Parameters (code defaults, not in
  `strategy.yaml`): `scout_steal_on` true, `scout_steal_from_s` 20, `scout_steal_gain` 12,
  `scout_steal_min_time_s` 25. Not yet triggered in a match.

**Still open after the matches.**
- P5 approach: stuck with the opponent close in every match.
- YC4 was not used in the best match (the P2 load went to the Y1 wall).
- The steal look and the late YC2/YC3 waiver have not triggered in a match yet.
- `_unlockable_circles` does not read the `requires_dropped_unless_late` rule.

**Older simplifications, still true.**
- Free boxes are reported anywhere in the sim (no field-of-view limit).
- Transit loss only happens on a horizontal face 0.
- A short load closes its zone for good.
- The rules brain only picks onto empty faces.
- A box lost in transit near a dock can stall the robot.

## 7. Decisions (Max, 2026-11-28)

- **Bitrate:** `can0` is 1 Mbit/s. The spec's 500 kbit/s was a mistake.
- **`odom_seq`:** left for later. The bridge sends 0.
- **`SMALL_ROBOT_MODE`:** switched at 85 s.
- **Lost box on faces 1 and 2:** no detection from the gripper current. The grippers only
  tell all 3 or 0.
- **Standing free boxes:** not picked.
- **Sensors:** every face has a VL53L8CX and a GS2. The holding detection's face is a
  parameter until the spec says which face.
- **Castle outline vs the spec's drop zone:** Max aligns both later. Ignored for now.
- **CAN IDs:** placeholders, to be updated later.
- **Sensor obstacles:** costmaps only. The opponent safety layer is to be reworked later,
  now that the opponent's real size is known.
