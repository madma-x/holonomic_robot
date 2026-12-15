# Sensor node interface (STM32 → CAN → Iota)

What the sensor node (STM32 + 3 × VL53L8CX, optionally 3 × GS2) outputs on the CAN bus, and what it expects to receive. Written for whoever builds the robot behaviour on the LattePanda Iota: navigation, picking, costmap. It describes **what the outputs mean**. How they're computed is in `vl53l8cx_stm32_algorithm.md`.

> **Placeholders to finalise:** CAN IDs (check against motor and odometry IDs), the spot index order (§3.1), and the holding-detection thresholds (§6, to calibrate on the real gripper).
>
> **Corrections (Max, 2026-11-28):** the bus is `can0` at **1 Mbit/s** (not 500 kbit/s). Every face has a VL53L8CX and a GS2. The CAN IDs below are placeholders, to be updated later.

---

## 1. Basics

| | |
|---|---|
| Bus | classic CAN 2.0, 11-bit IDs, 1 Mbit/s (`can0`) |
| Byte order | little-endian |
| Map frame | origin at the arena corner, x along the 3 m side, y along the 2 m side, metres. Yaw counter-clockwise from +x |
| Positions on the bus | millimetres, signed 16-bit |
| Node cycle | 15 Hz (one VL53L8CX frame), about 67 ms |
| Sending order per cycle | heartbeat `0x180` first, then all obstacle frames `0x1C0+n`. Spot frames `0x1A0+k` and free-box frames `0x1B0+n` on change and at 2 Hz. Events `0x181` immediately when they happen |

The STM32's FDCAN transmit buffer must be in **FIFO mode**, so frames go out in the order above.

---

## 2. What the node knows and doesn't

### 2.1 Two modes

Small robots only enter the match after a certain time, when few boxes are left. The node therefore has two modes, switched by the Iota (`SET_MODE`, §5.3; current mode in the heartbeat, §4.1):

| | `BOX_MODE` (default, from match start) | `SMALL_ROBOT_MODE` (after the Iota switches) |
|---|---|---|
| Pick spots | box per spot (§4.3) | box per spot (§4.3), unchanged |
| Our drop zone | box-shaped objects are **ignored**: neither boxes nor obstacles. Only your drops are checked (§4.6) | only objects at your own drop poses are ignored and checked; **anything else is an obstacle** |
| Anywhere else, incl. the opponent's zone | anything that fits a box (height and footprint) is a **free box** (§4.4), so you can go and take it | boxes already confirmed stay free boxes; **nothing new becomes a box**; every new object is an **obstacle** |
| A free box that moves (e.g. pushed) | re-measured at its new place | becomes an obstacle |
| Opponent, anything that doesn't fit a box | obstacle | obstacle |

Small robots never stand on a pick spot, so pick spots keep working the same in both modes.

Boxes touching each other are **not** separated. A group that doesn't fit a single box footprint is reported as an obstacle.

### 2.2 Objects

- **Boxes:** at pick spots (§4.3) or free boxes anywhere else (§4.4), with position, yaw and stack height. A free box is confirmed after it has been seen with a matching height and footprint (32 × 11 lying, 1–3 high, or 11 × 11 standing) in 4 frames, and it doesn't move.
- **Obstacles:** the opponent's body and arms, anything that doesn't fit a box, and in `SMALL_ROBOT_MODE` every object that isn't an already known box. That includes small robots (15 cm or taller) and new boxes.
- **Never reported as obstacles:** the floor, the walls, known boxes, boxes in your own drop zone (§2.1), and the stack you're holding (§6).
- **The opponent** is recognised by its lidar mast position, which the Iota sends (`0x101`). Obstacle points within 30 cm of the mast are typed as opponent, and nothing near the mast ever becomes a box.
- **Blind areas:**
  - between the three VL53 fields of view;
  - in front of each face, closer than about 30 cm at floor level;
  - the gripper-side sensor while it's covered by a held stack.

  Obstacles that drop out of view are held for up to 3 s (§4.2). The node can't report anything it has never seen.

---

## 3. Where boxes are recognised

### 3.1 Pick spots

10 pick spots, each starting with a 3-stack of 32 × 11 × 11 cm boxes. `th` = direction of the long side.

| Index | Name | x (m) | y (m) | th |
|---|---|---|---|---|
| 0 | hi_1 | 0.75 | 1.945 | 0° |
| 1 | hi_1_m | 2.25 | 1.945 | 180° |
| 2 | hi_2 | 1.25 | 1.945 | 0° |
| 3 | hi_2_m | 1.75 | 1.945 | 180° |
| 4 | lo_1 | 0.75 | 0.055 | 0° |
| 5 | lo_1_m | 2.25 | 0.055 | 180° |
| 6 | lo_2 | 1.25 | 0.055 | 0° |
| 7 | lo_2_m | 1.75 | 0.055 | 180° |
| 8 | mid_hi | 1.50 | 1.50 | 90° |
| 9 | mid_lo | 1.50 | 0.50 | 90° |

### 3.2 Drop zones

Two zones, mirror images of each other across the table's centre line (x = 1.5 m). Which one is yours depends on your team colour, set at match start with `SET_TEAM` (§5.3).

| Zone | Polygon vertices, map frame (m), in order |
|---|---|
| 1 | (0.000, 0.300), (0.455, 0.309), (0.599, 0.360), (0.883, 0.646), (0.945, 0.821), (0.947, 1.257), (0.898, 1.372), (0.545, 1.688), (0.441, 1.705), (0.000, 1.701) |
| 2 | (3.000, 0.300), (2.545, 0.309), (2.401, 0.360), (2.117, 0.646), (2.055, 0.821), (2.053, 1.257), (2.102, 1.372), (2.455, 1.688), (2.559, 1.705), (3.000, 1.701) (zone 1 with x → 3.0 − x) |

The node tests whether an object's centre is inside a zone with a standard point-in-polygon test.

- **Your zone:** box-shaped objects in it are ignored, so your own constructions never block your robot. Your drops are verified instead (§4.6).
- **Opponent's zone:** used to label free boxes (§4.4), so you know which ones are in their construction. Stacks there are up to 3 high, like at the pick spots.

When you drop boxes yourself, the `RELEASED` command (§5.3) carries the drop pose and count. The node then checks that place (§4.6) and remembers it, so it's ignored in both modes.

---

## 4. Outputs

### 4.1 Heartbeat: `0x180`, 15 Hz

| Byte | Field | Meaning |
|---|---|---|
| 0 | `seq` | +1 per cycle, wraps |
| 1 | `n_boxes` | number of spots currently in a `BOX_*` state |
| 2 | `n_obstacles` | number of `0x1C0+n` frames following in this cycle |
| 3 | `sensor_ok` | bit 0–2: VL53 #0–2 OK; bit 3–5: GS2 #0–2 OK, if fitted |
| 4 | `flags` | see below |
| 5 | `held` | low nibble: estimated boxes held, 0–3, `0xF` = unknown or not calibrated. High nibble: number of free boxes currently reported (§4.4), 0–15 |
| 6 | `cpu` | pipeline time, 0.5 ms units |
| 7 | `odom_seq` | odometry sequence number of the pose used this cycle |

Flags (byte 4):

| Bit | Name | Meaning | Suggested behaviour |
|---|---|---|---|
| 0 | `POSE_DEGRADED` | no `0x100` pose for > 300 ms, running on odometry | widen margins, slow down |
| 1 | `HOLDING` | the gripper-side sensor is covered by a held stack (§6) | |
| 2 | `GRIPPER_SIDE_BLIND` | the gripper-side sensor isn't usable for obstacles (set while `HOLDING`) | slow down when moving towards that face |
| 3 | `OVERRUN` | the cycle took longer than 67 ms | log it; outputs are still valid |
| 4 | `NO_MAST` | no valid `0x101` for > 1 s; the opponent's body shows up as plain `OBSTACLE` | keep larger margins around all obstacles |
| 5 | `NO_POSE` | never received a pose, or none for > 2 s | **don't use spot or obstacle positions** |
| 6 | `SMALL_ROBOT_MODE` | 0 = `BOX_MODE`, 1 = `SMALL_ROBOT_MODE` (§2.1) | |
| 7 | `TEAM` | 0 = your zone is zone 1, 1 = your zone is zone 2 (§3.2) | |

Heartbeats arrive every cycle (about 67 ms). If they stop, the node isn't running or the bus is down, and no other output from it is being updated.

### 4.2 Obstacles: `0x1C0 + n`, 15 Hz, n = 0 … n_obstacles − 1

The complete current obstacle list, sent every cycle right after the heartbeat. **Replace your whole obstacle list at each heartbeat**; don't merge across cycles.

| Byte | Field | Meaning |
|---|---|---|
| 0 | `id` | track id, stable while the node tracks that obstacle |
| 1 | `type` | 1 = `OPPONENT` (within 30 cm of the mast), 2 = `OBSTACLE` (anything else) |
| 2–3 | `x` | centre, mm, map frame |
| 4–5 | `y` | centre, mm, map frame |
| 6 | `r` | radius covering the visible part, cm, at least 5 |
| 7 | `vis` | bit 7: seen this cycle. Bits 0–6: remaining hold time if not seen, 0.1 s units |

- The disc covers only what the sensors saw: usually the near side of the object. The real object extends behind it, away from your robot, so inflate on that side generously.
- Opponent arms appear as separate `OPPONENT` discs where they actually are, including when extended.
- Up to 16 obstacles per cycle; the nearest are kept if there are more.

### 4.3 Spot state: `0x1A0 + k`, on change + every spot refreshed at 2 Hz

| Byte | Field | Meaning |
|---|---|---|
| 0 | `k` | spot index (§3.1) |
| 1 | `state` | bits 0–6: state (below). Bit 7: `REAPPEARED`, a box was confirmed here after a `PICKED` command |
| 2–3 | `x` | measured box centre, mm, map frame; the nominal spot position if not measured yet |
| 4–5 | `y` | as above |
| 6 | `yaw` | direction of the long side, 0–180° in steps of 180/256 |
| 7 | `age` | time since the box was last actually seen, 0.1 s units; 255 = never seen, or more than 25.4 s |

States:

| Value | Name | Meaning |
|---|---|---|
| 0 | `UNSEEN` | never looked at since start/reset; assume the 3-stack is there |
| 1 | `EMPTY` | the floor was seen empty at this spot |
| 2 | `PENDING` | something is there, not yet confirmed (fewer than 4 views, or top not seen) |
| 3 | `BOX_1` | 1 box high (11 cm) |
| 4 | `BOX_2` | 2 boxes high (22 cm) |
| 5 | `BOX_3` | 3 boxes high (33 cm) |
| 6 | `PICKED` | you sent `PICKED` for this spot; detections are ignored for the hold time (§7) |

- `x`, `y`, `yaw` come from many fused views: typically within 2–3 cm and a few degrees once `age` is small. Use them for the final approach instead of the nominal spot.
- A spot only goes from `BOX_*` to `EMPTY` when the floor there has really been **seen** empty. Not seeing it doesn't empty it; check `age`.

### 4.4 Free boxes: `0x1B0 + n`, on change + full list every 0.5 s

| Byte | Field | Meaning |
|---|---|---|
| 0 | `id` | free box id, stable while it's tracked |
| 1 | `zone_state` | high nibble: 1 = in the opponent's zone, `0xF` = elsewhere. Low nibble: state (below) |
| 2–3 | `x` | box centre, mm, map frame |
| 4–5 | `y` | as above |
| 6 | `yaw` | direction of the long side, 0–180° in steps of 180/256 |
| 7 | `age` | time since last actually seen, 0.1 s units; 255 = more than 25.4 s |

| State | Name | Meaning |
|---|---|---|
| 2 | `PENDING` | something box-sized there, not confirmed yet |
| 3 | `BOX_1` | 1 high, lying |
| 4 | `BOX_2` | 2 high, lying |
| 5 | `BOX_3` | 3 high, lying |
| 7 | `STANDING` | one box standing on end |

- Up to 15 free boxes. A free box is removed when the floor where it was is **seen** empty, or, in `SMALL_ROBOT_MODE`, when it moves. Then `FREE_BOX_REMOVED` is sent and it disappears from the list.
- Free boxes are never reported inside your own zone.
- In `BOX_MODE`, anything box-sized that stands still is a free box. That's fine before the small robots arrive, and it's why the mode switch exists.

### 4.5 Events: `0x181`, immediately

Events give you fast notice. The same information is also in the heartbeat and spot frames, so a missed event isn't fatal.

| Byte | Field |
|---|---|
| 0 | `event` (below) |
| 1 | `arg` |
| 2 | heartbeat `seq` at the time |
| 3–7 | reserved, 0 |

| Event | `arg` | When |
|---|---|---|
| 1 `HOLD_STARTED` | estimated boxes held (`0xF` if unknown) | gripper-side sensor became covered |
| 2 `HOLD_LOST` | 0 | it became uncovered while `EXPECT_HOLD` is active (§6): **you dropped the stack** |
| 3 `HELD_COUNT_CHANGED` | new count | the estimate changed while holding, e.g. the top box slipped off (needs calibration) |
| 4 `SPOT_EMPTIED` | spot k | `BOX_*` → `EMPTY` without a `PICKED` from you: **someone else took it** |
| 5 `BOX_REAPPEARED` | spot k | box confirmed at a spot after its `PICKED` hold: **the pick probably failed** |
| 6 `SENSOR_FAULT` | sensor index (0–2 VL53, 3–5 GS2) | a sensor stopped answering; also visible in `sensor_ok` |
| 7 `FREE_BOX_ADDED` | free box id | a new free box was confirmed (only in `BOX_MODE`) |
| 8 `FREE_BOX_REMOVED` | free box id | its place was seen empty (taken), or it moved in `SMALL_ROBOT_MODE` |
| 9 `DROP_CONFIRMED` | stack height | see §4.6 |
| 10 `DROP_FAILED` | 0 | see §4.6 |

### 4.6 Drop check (events 9 and 10)

After `RELEASED` with a pose, the node watches that place and sends one result, as soon as a sensor gets a clear view of it:

| Event | `arg` | Meaning |
|---|---|---|
| 9 `DROP_CONFIRMED` | boxes seen at that place (stack height 1–3, `0xF` if unclear) | a box-shaped object is within about 5 cm of the drop pose |
| 10 `DROP_FAILED` | 0 | the floor at the drop pose is seen empty |

- No result is sent while the place hasn't been seen, for example while you're still in front of it with the gripper-side sensor covered.
- After the result, the place stays in the node's memory as "own drop": it's ignored for obstacles and boxes in both modes.

## 5. Inputs the node needs from the Iota

### 5.1 Pose: `0x100`, 50 Hz (required)

| Byte | Field |
|---|---|
| 0–1 | x, mm |
| 2–3 | y, mm |
| 4–5 | yaw, 10⁻⁴ rad, range −π…π |
| 6 | `odom_seq`: odometry sequence number of the last odometry sample the EKF used |
| 7 | flags: bit 0 = Lighthouse valid in this estimate |

The node brings the pose forward to "now" using the odometry frames it hears on the bus, so **`odom_seq` must be correct**: that's how the 5–15 ms path delay is removed.

### 5.2 Mast: `0x101`, 15 Hz (required for the opponent type)

| Byte | Field |
|---|---|
| 0–1 | mast x, mm |
| 2–3 | mast y, mm |
| 4 | age of the lidar measurement, 10 ms units |
| 5 | valid (1) / not seen (0) |
| 6–7 | reserved |

Also add the lidar points near the mast to your own costmap: they catch opponent arms at lidar height, which the VL53s see only from a distance.

### 5.3 Commands: `0x102`, on event

| Byte 0 `cmd` | Byte 1 | Effect |
|---|---|---|
| 1 `PICKED` | spot k | spot → `PICKED`; detections ignored until the robot is ≥ 30 cm away and ≥ 1 s has passed |
| 2 `RESET_TRACKS` | 0 | forget all boxes and obstacles, all spots → `UNSEEN` (start of match) |
| 3 `EXPECT_HOLD` | 0 | the gripper closed; the node arms `HOLD_LOST` detection |
| 4 `RELEASED` | 0 | intentional drop; disarms `HOLD_LOST`. Bytes 2–3 x mm, 4–5 y mm, 6 yaw (180/256 steps): where the stack was put down. Byte 7: boxes dropped. The node checks that place (§4.6) and ignores it from then on |
| 5 `SET_SPOT` | spot k | byte 2 = state to force (e.g. `EMPTY` after an ArUco check) |
| 6 `SET_MODE` | 0 = `BOX_MODE`, 1 = `SMALL_ROBOT_MODE` | switches how new objects are classified (§2.1). Known boxes are kept |
| 7 `FREE_BOX` | free box id | byte 2 = 0: forget this free box (e.g. the camera says it isn't a box) |
| 8 `SET_TEAM` | 0 = your zone is zone 1, 1 = your zone is zone 2 | send at match start, before `RESET_TRACKS` |

---

## 6. Holding detection (gripper-side sensor)

A held stack sits less than about 3 cm from the gripper-side VL53L8CX. At that distance the sensor reports mostly **invalid zones or very short ranges**.

- **Covered:** at least `N_COVER` of the 64 zones are *not* "valid and farther than 15 cm", for 3 cycles in a row (0.2 s).
- **Free:** fewer than `N_FREE` such zones, for 3 cycles in a row.
- `N_COVER` (about 40) and `N_FREE` (about 15) are **placeholders to calibrate**: log the zone readings with and without a stack in the gripper, open and closed, in match lighting.
- While covered, that sensor's data is ignored for obstacles, spots and floor clearing (`GRIPPER_SIDE_BLIND`).
- **Held count:** the number of blocked zone rows changes with stack height. Once calibrated, `held` reports 1–3; until then it reports `0xF`.

---

## 7. Bus load from this node

About 1 heartbeat + up to 16 obstacles at 15 Hz, 10 spot refreshes and up to 15 free boxes at 2 Hz, plus rare events: typically 80–130 frames/s, about 1–2% of a 1 Mbit/s bus.
