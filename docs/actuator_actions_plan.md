# Actuators and match actions: plan

Status: **draft for Max to edit, nothing built yet** (2026-11-23).
Add notes anywhere. Open decisions are in section 2.

## 1. Where we are

The strategy already plays through one clean interface, `/face_tool`
(`PICK`, `DROP`, `FLIP`, `DROP_FLOOR`). Only the sim implements it. The plan is
to give the real robot a server for the same interface, so the strategy can run
on the robot with few changes.

| Finding | Where | Consequence |
|---|---|---|
| No real `/face_tool` server | `table_sim/sim_node.py` only | Strategy cannot act on the robot |
| Real launch starts last season's planner | `robot_application/launch/full_system.launch.py` | Starts `task_planner` and `mission_executor`; does not start `strategy_node`, `feetech_node`, `i2c_node` or the sequencer |
| Angles are hardcoded for last season's mechanism | `robot_application/arm_layout.py` | 2 shared lifts and 4 arms, changing a pose means editing Python |
| Cancel does not reach running moves | `actuator_sequencer.py` | Cancel is only checked between batches, running servo and pump goals continue |
| A failed parallel step leaves the others running | `actuator_sequencer.py` `_run_batch` | No cleanup or known state after a failure |
| **Old driver used wrong ST3215 registers** (fixed in Phase 2) | `feetech_node.py` wrote torque to 24 (EEPROM minimum starting force), speed to 44 (goal time), and assumed 300° per turn | Servos used with it may have a changed starting force; `feetech_node` now warns at init |
| **Servo moves report success on timeout** | `feetech_node.py` `_execute_move` | A blocked servo looks like a completed move, must be fixed before any grab check |
| Servo current is not read | `feetech_node.py` reads position and speed only | Needed for the pick grab check |
| End of match resets the arms | `game_state_manager.py` | Must be replaced by the post-match sequence |
| Sim door differs from the real door | `world.py`, `core.py` door phases | Sim has posts + lid, with no drive or arm steps |
| Sim and real timers end at 85 s, the match is 100 s | `field_2027.yaml`, `robot_application.yaml` | Needs a task deadline (85 s) and a match end (100 s) || No per-actuator travel, speed or torque settings | `feetech_node.py`, `i2c_node.py` | A wrong angle can drive into the mechanism; tolerance is hardcoded to 2° |
| PWM servos have no position feedback | `PwmServoCommand` | "Done" only means a timer expired |
| `rp2040_bridge` does not exist yet | Only a MicroPython GPIO test script and `gpio_manager` | Pumps, small servos, start cord and Lighthouse all depend on it |
| `gpio_manager` uses the RP2040 serial port | `gpio_latte`, `/dev/ttyACM0` | Must be removed when the bridge takes over the port |
| **Nothing publishes `/safety_state` yet** | `can_node`, `feetech_node`, `i2c_node` and the GUI only subscribe, the old `safety_node` was removed | Actuators stay disabled on the robot until `rp2040_bridge` publishes it |
| Rejected tool goals are invisible to the brain | `strategy_node.py` `_on_goal_response` | The brain gets no failure result |
| Robot stands still during pick and drop | `core.py` `obs.tool_busy` branch | Main time gain available from async actions |
| Load is only a belief from action results | `core.py` `faces`, `vertical`, `vertical_slots` | A lost box or dead face is not noticed |
| Bags exist only in the sim, in `/tmp` | `sim.launch.py record:=true` | No match record on the robot |

## 2. Decisions needed from Max

| # | Question | Proposed default |
|---|---|---|
| D6 | Which faces can work at the same time (power, shared parts)? | All, limited by a max number of simultaneous pumps and servos |
| D11 | Do egg and launcher run in parallel? | Sequential until defined, inside the 85-100 s window |
| D15 | Real Feetech IDs, PWM channels and pump pins | Dummy IDs until the hardware tests |
| D18 | RP2040 firmware language | C/C++ (pico-sdk) with PIO for Lighthouse timing. The board runs MicroPython today (`gpio_latte` types into its prompt), too slow for the Lighthouse solver |
| D20 | Exact x position of the half-table wall | Placeholder 1.56 m, just after the centre stacks, to measure |

### Decided by Max (2026-11-23)

- **Hardware path:** `i2c_node` is removed. `rp2040_bridge` handles I2C (pumps,
  PWM servos) and GPIO, and receives the global pose that the RP2040 computes
  from Lighthouse V2.
- **Face 0:** 3 pumps (IDs 1 to 3, one per box), 3 Feetech servos (2 elevators,
  1 flipper), 2 small PWM servos. Elevator 1 does pick and flip, elevator 2
  lifts the door's third box.
- **IDs:** dummy values for now.
- **Safety state:** read on a GPIO of the RP2040. `rp2040_bridge` publishes
  `/safety_state`; `can_node` and the actuator nodes subscribe.
- **Face 0 pick:** elevator down, pumps on, raise the elevator by 1 cm.
- **Face 0 sensing:** no carrying sensor for now.
- **Timing:** the match lasts 100 s. Current tasks finish and the robot tries to
  return home by **85 s**, when the small robots come out.
- **After 85 s:** the robot may still move until 100 s, but must be inside the
  starting zone for the egg and launcher.
- **At 100 s:** pumps are deactivated in every case.
- **Small-robot detection:** out of scope for this plan, Max will develop it later.
- **Test table:** yellow half, including the 2 centre stacks, with a wall just
  after them.
- **Flip:** move the elevator (Feetech), then rotate the stack (flipper Feetech).
- **Pick on faces 1 and 2:** move 2 Feetech servos. Grabbed = setpoint reached
  **and** minimum servo current reached (from the Feetech current data).
- **Side faces when empty:** grippers are in their stowed position.
- **Vertical drop:** lower the elevator until the box touches the ground, release,
  then back up to vertical carry if boxes are left.
- **After a flip:** the elevator is at vertical carry height. Once all vertical
  boxes are dropped, flip back to the horizontal setup.
- **Door:** the 10-step sequence in section 4.
- **Golden egg and ball launcher:** run after 85 s, inside the starting area.
  Actuators to be defined later.
- **End of match:** release all, with the pumps off at 100 s at the latest.
- **Safety:** cuts actuator power. When safety is removed, actuators reinitialize
  and go to their stowed poses.
- **GUI:** a **Check actuators** button.
- **Feetech model:** ST3215, 7.4 V.
- **Power rails (2026-11-28):** everything on the logic side is 3.3 V. The power PCB has
  separate logic and actuator rails. The safety button cuts the actuator rail: pumps,
  PWM servos, Feetech power and the MKS42 stepper drivers. The RP2040, the I2C chips
  and the Feetech controller stay powered, so the RP2040 link stays up during a cut.
- **Flip back:** can run while driving, once the robot is away from the last
  vertical drop.
- **Driving:** normal speed allowed while moving boxes. A flip requires being in
  the castle area, which already limits movement.
- **Sensing:** no vacuum sensor or pump current.
- **Tools:** no teach-by-hand. Tuning and validation use a custom match on a half table.

## 3. Target architecture

```text
adaptive_strategy (core.py + strategy_node)
     |  /face_tool (same interface)        ^ /robot/load
     v                                     |
game_actions: pick, drop, flip, door steps, load tracking
     |
action_engine: runs YAML actions, async jobs, resource locks, faults, events
     |
driver API: feetech | pwm | pump | mock
     |
feetech_node (7 servos)   rp2040_bridge (pumps, PWM, GPIO, RP2040 pose)

Everything publishes events -> match_recorder -> one folder per match
```

Keep the `robot_actuators` package and replace its contents. `mock` drivers
allow the same actions to run in the container with no hardware.

### `rp2040_bridge`

One ROS node owns the RP2040 serial link, with framed messages and checksums:

- **Outputs:** pumps through the MCP23017, small servos through the PCA9685.
- **Inputs to the Iota:** start cord, safety button, and the **pose already
  estimated by the RP2040**. Photodiode signals never reach the Iota.
- **Lighthouse on the RP2040:** the firmware captures the photodiodes, decodes the
  sweeps and computes the pose. It sends x, y, yaw, quality, the capture
  timestamp and small diagnostics (bases seen, solver residual).
- **Publishes:** `/safety_state` (20 Hz, power state for the reset), pump state, GPIO state, link
  health, Lighthouse pose and quality.
- **Timestamps:** the bridge converts the RP2040 capture time to ROS time, so
  fusion can compensate for solver and serial delay while the robot is driving.
- **Firmware:** I2C and serial on one core, Lighthouse capture and pose solving on
  the other (with PIO), so I2C traffic cannot delay the capture.
- **Link loss:** the RP2040 holds its outputs so boxes are not dropped and the fault
  is logged. The bridge stops publishing `/safety_state`; after 2 s the actuator
  nodes treat it as safety off (jobs abort, reset when it comes back).
- **Start cord:** calls `/game/start_match`, replacing `gpio_manager`.
- **Mock mode:** the same node API works without the board.

Fusing this pose with odometry and ArUco on the Iota is a separate task. The
bridge only forwards the RP2040's estimate and its quality.

#### What the old nodes tell us

| Old node | What it does | Keep in the bridge | Change |
|---|---|---|---|
| `gpio_latte` `gpio_manager` | Start cord on RP2040 GPIO 28, pull-up, polled every 20 ms by typing `print(_latch_pin.value())` into the MicroPython prompt on `/dev/ttyACM0` (115200). Debounce 50 ms, 1.5 s lockout, calls `/game/start_match` only if `match_ready` and not `match_active` | Pin, pull-up, debounce, lockout, the `match_ready` gate | The firmware detects and timestamps the edge itself, no prompt scraping. `start_latch_trigger_value` is declared but unused, and the log says "falling edge" while the code triggers on 0 → 1: make the direction a real setting |
| `i2c_node` PCA9685 | 0x40, 50 Hz, 500-2500 µs for 0-180°, full-off per channel, all-off on safety | Pulse mapping and limits | Moves into the firmware. Channel and pulse limits come from `actuators.yaml` (`door_arm_left/right`) |
| `i2c_node` MCP23017 | 0x20, all 16 pins outputs, one pin per pump, shadow latch | Port/pin per pump | Pump IDs 1-3 (the old config used 0 and 1) |
| `i2c_node` ROS API | `/pump_cmd`, `/pwm_servo_cmd` in, `/pump_state` 5 Hz (with `DISABLED_BY_SAFETY`), safety watchdog 0.5 s, `ControlPump` timed action | Same topics and messages, so the action engine does not change | `ControlPump` is dropped (the engine never used it) |
| `i2c_node` hardware | Linux `/dev/i2c-1` through smbus2, written for a Raspberry Pi | Nothing | The Iota has no such bus: I2C goes through the RP2040 |

#### Bridge plan

**Serial protocol** (USB CDC, `/dev/ttyACM0`): COBS-framed binary packets with a
CRC16, a type byte and a sequence number. Every RP2040 packet carries its
microsecond uptime.

| Direction | Packet | Content |
|---|---|---|
| Iota → RP2040 | `CONFIG` | Pump map (id → port, pin), PWM channels and pulse limits, cord pin and direction |
| | `PUMP` | Pump id and on/off |
| | `PWM` | Channel and pulse in µs, or off |
| | `HEARTBEAT` | Every 100 ms |
| RP2040 → Iota | `STATUS` at 50 Hz | Safety pin, cord pin, pump outputs, PWM outputs, I2C error counters, config hash |
| | `EVENT` | Cord edge, safety edge, I2C fault, with the capture time |
| | `POSE` | x, y, yaw, quality, capture time, bases seen, solver residual |
| | `ACK`, `LOG` | Command replies, text for `ros.log` |

**Safety is hardware** (Max, 2026-11-28): the safety button cuts the power of the
pumps, arms and motors directly. Software adds no safety layer. The software
safety state only puts the system back in a clean state once the button is
released:
1. The RP2040 reports the power state in `STATUS`. On a power-cut edge it clears
   its pump and PWM outputs, so nothing re-energizes by itself at release.
2. The bridge publishes `/safety_state` (reliable, transient local, 20 Hz) while the
   link is up. On SAFE_OFF → SAFE_ON, `feetech_node` reinitializes the servos and the
   engine runs `reset` (everything to stow). The watchdogs in `feetech_node` and the
   engine are 2 s, since the hardware has already cut the power.
3. **100 s pump cut in the firmware:** the RP2040 sees the start-cord edge, so it
   runs its own match timer and turns the pumps off at 100 s even if the Iota has
   crashed, alongside `game_state_manager`'s cut and the engine's match-over stop.

**On link loss the RP2040 holds its outputs**, so the boxes are not dropped (as
decided above). It turns them off at the 100 s mark or on a power cut.

**Time sync:** the bridge keeps the smallest (receive time - RP2040 time) offset
over a sliding window, and converts every capture time to ROS time with it.

**ROS node** (Python, pyserial):

| Subscribes | Publishes | Calls |
|---|---|---|
| `/pump_cmd`, `/pwm_servo_cmd` | `/safety_state`, `/pump_state`, `/rp2040/status` (link, rates, errors, offset), `/start_cord`, `/lighthouse/pose` (`PoseWithCovarianceStamped`, frame `map`) | `/game/start_match` on a cord edge, with `gpio_manager`'s gate |

It reads pump and PWM settings from `actuators.yaml`, and the port, cord pin and
direction from its own config. It refuses to run if the RP2040's config hash
differs from what it sent.

**Mock mode:** a Python RP2040 simulator speaks the same protocol over a pseudo
terminal, so the bridge, engine and GUI run in the container without the board,
like `feetech_node`'s `mock_bus`.

**Status (2026-11-28): step 1 is built** in `src/rp2040_bridge`: the protocol
(`PROTOCOL.md`, for the future C firmware), the clock sync, an RP2040 simulator
(`rp2040_sim`, on a pseudo terminal) and the bridge node. Test it with
`ros2 launch rp2040_bridge rp2040_bridge.launch.py sim:=true`. Pump pins in
`config/bridge.yaml` are dummy values. Not yet started by `full_system.launch.py`.

**Firmware (2026-11-28): step 2 is written, not yet run on the board**, in
`firmware/rp2040_bridge/` (C, pico-sdk 2.1.0, `rp2040_bridge.uf2`). The protocol and
logic are plain C, tested natively against the Python codec. Pins in
`src/board_config.h` are placeholders. The 100 s pump cut starts from the cord, or
from the bridge (`MATCH_START`) when the match is started from the GUI or a shell.
It turns the pumps off once and does not lock them.

**Order of work:**
1. Protocol definition, Python codec, simulator and bridge node, tested in the container.
2. Firmware core 0: USB, I2C, GPIO, safety cut, cord, 100 s timer. Bench test with
   the board: each pump and arm from `actuator_jog` and `action_run`, safety
   button, cord, unplugging the USB.
3. Remove `i2c_node`, `gpio_latte` and `ControlPump`, and start the bridge in
   `full_system.launch.py`.
4. Firmware core 1: Lighthouse capture with PIO and the pose solver, then `POSE`
   packets. Fusion on the Iota stays a separate task.

### Config: one place for limits and poses

`robot_actuators/config/actuators.yaml` (values below are examples):

```yaml
actuators:
  face0.elevator:
    driver: feetech
    id: 1
    limits: {min_deg: 80, max_deg: 170, max_speed_deg_s: 280, torque_pct: 60}
    tolerance_deg: 2.0
    timeout_s: 1.5
    poses: {stow: 85, flip_clear: 100, vertical_carry: 115, vertical_drop: 130, pick_raised: 154, drop: 160, pick: 164}
  face1.grip_a:
    driver: feetech
    id: 4
    limits: {min_deg: 40, max_deg: 150, max_speed_deg_s: 280, torque_pct: 50}
    tolerance_deg: 3.0
    min_grip_current_ma: 200
    timeout_s: 1.0
    poses: {stow: 45, grip: 120}
  face0.pump1:
    driver: pump
    id: 1
    settle_on_s: 0.15
    settle_off_s: 0.20
```

Planned actuators: face 0 has `elevator`, `elevator2`, `flipper` (Feetech),
`pump1..3` (one per box) and `door_arm_left/right` (PWM). Faces 1 and 2 each have
2 Feetech servos, for 7 Feetech in total. `egg.*` and `launcher.*` are added once
defined. All IDs are dummy values until the hardware tests.

### Actions: readable, no Python for a normal change

`robot_actuators/config/actions.yaml`:

```yaml
pick_side:              # faces 1 and 2
  args: {face: [face1, face2]}
  steps:
    - parallel:
        - move: {actuator: "{face}.grip_a", pose: grip}
        - move: {actuator: "{face}.grip_b", pose: grip}
    - check: {actuators: ["{face}.grip_a", "{face}.grip_b"], at_setpoint: true, min_current: true, hold_s: 0.05}
    - event: clear_to_move     # strategy may leave now
  on_fail: stow_side
```

The current check samples after the move settles, so the current spike while
moving does not count as a grab. The `grip` pose must be reachable with a box in place:
if the box stops the servo before the tolerance, the setpoint is never reached
and a good grab reads as a failure. Calibrate this on the half table.

Step types: `move`, `pump`, `wait`, `parallel`, `call` (another action),
`event`, `wait_event`, `check` (position or current).

`best_effort: true` keeps parallel branches independent, so one dead gripper
cannot stop `release_all` from turning the pumps off. A sequence still stops at
its failure: `reset` never rotates the flipper if the elevator did not clear.

### Authoring workflow

1. `actuator_check`: validates the YAML before anything moves (unknown names,
   poses outside limits, resource conflicts, missing failure handling).
2. `actuator_jog face1.grip_a`: moves one actuator at low speed, inside its
   limits, and prints position and current. Poses are then edited in the YAML.
3. `action_run pick_side face:=face1 --mock`: dry run with a printed timeline.
4. `action_run pick_side face:=face1 --slow 0.3`: first real run at 30% speed.
5. `action_run pick_side face:=face1 --repeat 20`: reliability run with timing stats.
6. **Custom test match** on the half table: real driving and real actions.
7. Measured durations are exported to `sim.yaml`, so the strategy plans with real timings.

### Custom test match (half table)

A YAML scenario runs the same `/face_tool`, Nav2 and logging stack as a real
match, on the robot or in the sim, with no opponent:

```yaml
name: door_y5
field: field_half_table.yaml
start: {zone: yellow}
load: {face0: 3}        # boxes placed by hand before the start
steps:
  - goto: Y5_door_dock
  - action: door
  - expect: {face0: 0}
  - action: post_match
options: {step_by_step: true, repeat: 5, stop_on_fail: true}
```

`field_half_table.yaml` covers the yellow half: the start zone, all yellow drop
zones, the 4 yellow edge stacks and the 2 centre stacks. A real wall stands just
after the centre stacks (placeholder x = 1.56 m, D20), so those stacks are only
approached from the yellow side (`-x`).

Three levels: one action at a fixed pose, a scripted sequence, and the real
strategy restricted to the half-table stacks and zones. `--step` waits for a
key press between steps. Each run produces a normal match folder and a pass/fail
report per step.

### Asynchronous actions

- Every run is a **job** with an ID, and can be started, awaited or cancelled.
- Each action's **resources** are derived from its steps. Two jobs can overlap
  if they share no actuator.
- Conflict policy per call: `reject` (default), `queue` or `preempt`.
- Cancel reaches the running hardware command, then runs the action's cleanup.
- **Events** let motion and actuators overlap: `clear_to_move` frees the robot
  before the lift finishes.
- **Prepare actions** can run while driving, such as pre-positioning a face
  before arriving at a stack.
- **Interlocks** block unsafe states, such as a pose that extends the footprint
  while the robot is moving fast. They are built with the game actions (Phase 5).

## 4. Phases

Each phase ends with a result for Max to validate.

Status (2026-11-28): Phases 1 to 5b are built and tested on simulated hardware,
and last season's code is removed (section 7). None has run on a real servo, pump
or RP2040 yet.

**Phase 5, what was built:**
- **Match clock** (`game_state_manager`): tasks end at 85 s (`/game/match_active`
  and `/game/time_remaining` keep their meaning, so the strategy and recorder do
  not change). `/game/phase` is `POST_MATCH` from 85 s and `FINISHED` at 100 s.
  `/game/match_time` is the time since the start.
- **Pump cut at 100 s**, and on `/game/stop_match`: `game_state_manager` sends pump
  off on `/pump_cmd` for 1 s, without going through the engine.
- **Engine match over:** at `FINISHED` every job stops (reason `match_over`, no
  cleanup) and new jobs are refused until the match is reset or restarted.
- **`post_match_node`:** at 85 s it waits 0.5 s, checks that the whole footprint is
  inside the start zone (TF), runs `golden_egg` and `ball_launcher` if they are
  defined, then always runs `release_all`. Each task must end 1 s before 100 s.
  The report goes to `/post_match/status` and the match folder.
- **`test_match`:** half-table scenarios in `robot_application/config/test_matches/`
  (`actions_bench`, `pick_side_P1`, `pick_pump_P5`, `towers`, `door_y5`). It drives
  with Nav2 like the strategy and runs actions on the engine. It checks every
  result, refuses targets past the wall or off the table, and saves
  `test_report.json` in the match folder.
  `ros2 run robot_application test_match.py door_y5 --step` waits for Enter before each step.
- **Checked:** unit tests, post-match inside and outside the zone with a
  shortened clock, and `pick_side_P1`, `door_y5` and `towers` once each in the sim
  with mock actuators.

**Phase 5b, what was built:** `/actuators/self_test` on the action engine
(refused during a match): Feetech to stow, a 5° move inside the limits, back to
stow, then position, current, temperature and voltage. PWM and pumps only get
their commands checked (no feedback). A servo at 60 °C or more fails. A **Check
Actuators** button sits on the Controls and Diagnostics tabs, with failures listed
first, and arming is refused while the last check failed. Checked with unit tests
and the service on the mock servo bus, but not in the Qt window (no PySide6 in the
container).

**Left out of Phase 5:**
- `drop_floor` needs no new action: it maps to `drop_pump` or `drop_side` in the
  `/face_tool` server (Phase 6).
- The sim's post-match phase moves to Phase 6, with the `/face_tool` door stages.
- Interlocks are not needed while driving at normal speed with boxes is allowed.
- The door's step 7 drive offsets in `door_y5` are placeholders, to measure on the
  table.

**Phase 6, what was built (2026-11-28):** `/face_tool` server for the real robot,
`robot_application/face_tool_node.py` (launched by `full_system.launch.py` next to the
engine), with the sim's contract and messages. `face_tool_logic.py` (no ROS) holds the load
and maps each goal to engine actions; the node runs them with `run_action`.
- **Mapping:** PICK = `pick_pump` / `pick_side`; DROP and DROP_FLOOR = `drop_pump` /
  `drop_side` (everything held); FLIP = `flip` or `flip_back`; vertical DROP with count 1 =
  `drop_vertical slot` from the lowest occupied slot (`drop_vertical_last` for the last box);
  count 0 = door posts (`drop_posts`). Refusals use the sim's messages.
- **Pick counts:** a good grab returns the strategy's expected count (goal `count`, else the
  free slots); empty = success with 0; misaligned, blocked, hardware = failure with 0.
  Face 0 results are unverified. Two hardware/blocked failures in a row make a face `suspect`
  (reported, not refused). The strategy now sends its believed stack count with PICK (the sim ignores it).
- **Auto flip_back:** after the last vertical box the load is horizontal and empty at once (as in
  the sim); the server runs `flip_back` in the background once the robot is 0.10 m
  (`flip_back_min_move_m`) from the drop (TF). Face-0 goals wait for it (feedback
  `waiting_flip_back`). With no TF it waits.
- **Load:** `/robot/load` (JSON, latched) on every change. SAFE_OFF aborts goals and marks faces
  `suspect`; SAFE_ON resets to empty; `/game/phase` SETUP resets. `/face_tool/set_load`
  (`{"face0": 3}`) hand-loads a bench setup, refused during a match.
- `actions.yaml`: `door_a` is split into `drop_posts` and `door_lid_start`; `door_a` stays as a
  composite for `door_y5`.
- **Checked:** unit tests (`test_face_tool_logic.py`) and one run on mock Feetech + engine
  (pick/drop face 1, flip and 3 vertical drops, flip_back waiting for a move, door sequence),
  with `door_drive_enabled:=false`. Not run with Nav2 or real hardware.

| Phase | Work | Validation |
|---|---|---|
| 0. Inventory | Answer the open decisions, draw the real actuator map | Max approves the map |
| 1. Config and checker | Schemas, `actuators.yaml`, `actions.yaml`, `actuator_check`, mock drivers | Bad configs are refused, unit tests pass |
| 2. Drivers and tools | Report timeouts as failures, enforce limits, speed, torque, read current/temp/voltage, jog | A blocked servo reports failure, each actuator stops at its limits |
| 2b. `rp2040_bridge` | Firmware, serial protocol, pumps, PWM, GPIO, start cord, then Lighthouse pose solved on the RP2040 | Each output works from ROS, link loss is handled, the received pose is timestamped and logged |
| 3. Engine | Async jobs, locks, cancel, timeouts, failure cleanup, events | Mock tests, then two faces running concurrently |
| 4. Logs and bags | Section 6, early so all bench tests are recorded | A bench run produces a complete match folder |
| 5. Game actions and test match | Pick, drop, drop floor, flip, door, release all, post-match, half-table scenarios | 20 repeats of each on the half table, success rate and timings |
| 5b. GUI check | **Check actuators** button in `robot_gui`, running `self_test` and showing a result per actuator | A disconnected or blocked servo shows as failed |
| 6. Real `/face_tool` (built, bench-tested on mocks) | Server with the sim's contract, door stages, real result counts and messages | Strategy drives the mock, then the real actuators in a test match |
| 7. Strategy load | Section 5 | Headless tests with a lost box and a dead face, then an RViz sim match |
| 8. Async in strategy | Use `clear_to_move`, prepare actions | Sim comparison of match time and score || 9. Remove last season | Section 7 | Clean build, real launch starts only the new stack |
| 10. Rehearsal | Full match on the table, start cord to parking | Repeated matches, bag reviewed after each |

### High-level actions

| Action | Content | Notes |
|---|---|---|
| `pick_side` | Faces 1 and 2: move 2 Feetech servos | Grabbed = setpoint reached and minimum current |
| `pick_pump` | Face 0: elevator down, pumps on, raise 1 cm | Always `unverified`, no sensor for now |
| `drop_pump` / `drop_side` | Put a horizontal stack down | Side grippers return to stow, the face 0 elevator stays down |
| `drop_floor` | Put a horizontal stack down for a regrip | Already used by the strategy |
| `flip` | Elevator clear, flipper to vertical, elevator to vertical carry | Castle area only |
| `flip_back` | Elevator clear, flipper to horizontal | After the last vertical box, runs while driving once the robot is away from it |
| `drop_vertical` | Lower to the ground, release one pump, back to vertical carry | When boxes remain |
| `drop_vertical_last` | Lower to the ground, release the pump | Last box, followed by `flip_back` |
| `door` | The 10 steps below | Actuators and driving alternate |
| `golden_egg` | To be defined | After 85 s, refused outside the starting zone |
| `ball_launcher` | To be defined | After 85 s, refused outside the starting zone |
| `release_all` | Grippers to stow, all pumps off | End of match, cannot be blocked by another job |
| `post_match` | `golden_egg`, `ball_launcher`, then `release_all` | Egg and launcher are skipped outside the zone |
| `reset` | All actuators to stow, in a collision-safe order | Before each match, and automatically when safety is removed |
| `self_test` | Each actuator: ping, small move, read position, current, temperature, voltage | GUI **Check actuators** button, refused during a match, blocks arming on failure |

### What counts as a failed pick

| Case | Detected by | Result to the strategy | Robot |
|---|---|---|---|
| Good grab (faces 1, 2) | Both servos at setpoint, both above minimum current | Success | Leaves with the stack |
| **Empty** | Both at setpoint, both below minimum current | Success with 0 boxes, so the stack is marked empty | Grippers stow |
| **Misaligned** | Only one servo above minimum current | Failed, the stack is probably still there | Grippers stow, strategy may retry |
| **Blocked** | A servo misses its setpoint before the timeout | Failed, the stack is probably still there | Grippers stow, strategy may retry |
| **Hardware** | Servo offline, command refused, power cut | Failed, face marked `suspect` or `disabled` | Grippers stow if powered |
| Face 0 | Only elevator or command errors, no box sensor | Success is assumed when the moves complete | Failure turns the pumps off |

Servo current cannot count the boxes, so a good grab reports the number the
strategy believes is in that stack.

### Door sequence

| # | Step | Owner |
|---|---|---|
| 1 | Flip face 0 (elevator clear, rotate, vertical carry) | Actuators |
| 2 | Lower to the ground, release boxes 1 and 2 (posts), back to vertical carry | Actuators |
| 3 | Flip back, third box still held | Actuators |
| 4 | Rotate the 2 small arms 90° | Actuators |
| 5 | Release the pump of the third box | Actuators |
| 6 | Move the second elevator up | Actuators |
| 7 | **Drive forward and lateral** | Strategy, `FollowPath` |
| 8 | Bring the elevator down | Actuators |
| 9 | **Back out** | Strategy, `FollowPath` |
| 10 | Rotate the small arms back in | Actuators |

**Phase 6 (2026-11-28):** through `/face_tool` the strategy keeps the sim's sequence (FLIP, DROP
count 0, FLIP, DROP) and the server maps it to `flip`, `drop_posts`, `flip_back`, then the lid
(`door_lid_start`, drive, `door_b`, back out, `door_c`). **For now the server performs the two
drives itself**, straight `FollowPath` moves from the current pose in face 0's frame:
`door_drive_forward_m` 0.03, `door_drive_lateral_m` 0.02 (placeholders), `door_back_out_m` 0.15;
`door_drive_enabled: false` skips them for bench tests.

The strategy runs the door as a resumable state machine: `door_a` (steps 1-6),
drive, `door_b` (step 8), back out, `door_c` (step 10). Step 7's offsets go in the
field config. The sim gets the same stages and timings, replacing its current
posts + lid model. A failure before step 5 can still keep the third box; after
step 5 the only safe recovery is to finish or back out.

### Post-match and safety

| Match time | Robot |
|---|---|
| 0-85 s | Normal strategy, then return home before 85 s |
| 85 s | Task deadline, small robots come out |
| 85-100 s | If inside the starting zone: `golden_egg`, `ball_launcher`. If outside: stop and skip them |
| Before 100 s | `release_all` once the egg and launcher are done |
| 100 s | Hard stop: pumps off in every case, even if a job is still running |

- The strategy keeps its 85 s clock, so its time logic does not change. A new
  `match_total: 100` drives the post-match phase, in the sim and on the robot.
- **Inside-zone check:** uses the full robot footprint, before each of the two
  tasks.
- **Outside the zone at 85 s:** the robot stops, because small-robot detection is
  not part of this plan. Egg and launcher are skipped.
- The 100 s pump cut runs independently of the strategy and job engine, so a
  stuck job cannot prevent it. The old end-of-match arm reset is removed.
- **Sim:** add the post-match phase with the same timings, and check the robot is
  inside the start area.
- **Safety cut:** actuator power is removed, so boxes on the pump face are lost and
  grips may open. All jobs abort and the load becomes `unknown`.
- **When safety is removed:** servos reinitialize, then `reset` runs automatically
  and sends every actuator to stow. Nothing is held after it, so the load becomes
  empty. A servo that does not come back is reported as a fault.

## 5. Strategy: the carried state

> **Superseded in part (2026-11-28):** no adaptation to a dead face (faces are
> reliable enough). Lost or unpicked boxes, the new face 0 pick with arms and the
> box sensors are planned in [face0_pick_and_load_plan.md](face0_pick_and_load_plan.md).
> Open values and decisions: [open_points.md](open_points.md).

Add a `/robot/load` topic, built from action results and any sensors:

```text
per face: count, orientation, occupied vertical slots,
          health (ok | suspect | disabled), busy job
```

- `core.py` receives it through `Observation`, so it stays free of ROS and
  still runs headless. The sim publishes the same data.
- The brain reconciles it with its own `faces` / `vertical` / `vertical_slots`
  rather than maintaining a separate truth.
- **Number of usable sides:** capacity becomes the sum of healthy faces. If a
  face dies, its pick and drop choices disappear and the plan adapts.
- If face 0 is lost, flip, towers and door are removed from the options.
- Handle partial picks, a lost box, and a drop that fails with boxes still held.
- Faces 1 and 2 are checked by servo current. Face 0 stays `unverified`: the
  strategy trusts it and logs it as unconfirmed, so a box lost from face 0 goes
  unnoticed for now.
- Cheap check to try on the half table: log the elevator's Feetech current after
  the 1 cm raise. If 0, 1, 2 and 3 boxes are clearly distinct, it can become a
  warning without adding a sensor.
- The search planner (`plan_state.py`, `planner_brain.py`) starts from the real
  load instead of an assumed one.
- Add headless scenarios: 1 or 2 usable faces, box lost in transit, flip failure.

## 6. Logs and a rosbag for each match

`match_recorder` creates one folder per match:

```text
~/matches/2027-05-21_14-32-08_blue_m07/
  bag/              rosbag (MCAP, split into short files)
  events.jsonl      one structured line per action, step, fault, decision
  ros.log           all node logs
  config/           actuators, actions, strategy, Nav2 params used
  version.txt       git SHA + uncommitted diff
  summary.json      score estimate, boxes, timings, faults, disk use
```

- **Recording starts at arming** and stops a few seconds after `post_match`
  finishes, so the setup, egg, launcher and final state are included.
- Half-table test matches use the same recorder, tagged with the scenario name.
- **Short bag splits** limit what is lost if power is cut right after a match.
- Record pose, odom, `/cmd_vel`, scan, opponent estimate, Nav2 status, TF, game
  state, servo and pump states, load, events and detections.
- **Do not record raw camera frames by default.** The LattePanda has limited
  CPU and disk. Keep low-rate compressed frames as an option, measured first.
- Disk guard: refuse to lose a match silently, warn at arming, rotate old matches.
- Every step logs: job ID, action, actuator, target, reached value, error,
  duration, result, and match time.
- `match_report <folder>`: a timeline of drives, actions, faults and load, reusing
  the existing replay tools (`bag2frames`, `replay_match`) where possible.

## 7. Removing last season

Done on 2026-11-24, at Max's request, after Phase 4 (not committed yet).

| Status | Items |
|---|---|
| **Removed** | `task_planner`, `mission_executor`, `mission_base`, `handlers/`, `arm_layout`, `arm_sequences`, `season_task_composers`, `task_definitions`, `task_adapters`, `pick_place_*`, `drop_target_manager`, `world_state_manager`, `pick_drop_locations.yaml`, `run_arm_sequence`, `safety_arm_reset`, their tests, `strategic_planner.launch.py`, `pick_place_mission.launch.py`; `ExecuteSequence`, `ActuatorStep`, `ControlGripper`, `actuator_sequencer` and its launch and config |
| **Updated** | `game_state_manager` (no planner calls, no end-of-match arm reset), `robot_gui` (strategy, recording and last action instead of planner rows), `full_system.launch.py` (starts `feetech_node`, `action_engine`, `match_recorder`), `feetech_node` (MoveServo only) |
| **Removed (vision alignment)** | `aruco_manager` package, `motion_controller_node` and `pid_controller`, `alignment.launch.py`, `motion_controller.launch.py`, `alignment_config.yaml`, `motion_controller_stack.launch.py`, `aruco_alignment_stack.launch.py`, the `aruco_pose_debug` UI node, and `ArmAssignment`, `ClusterPickability`, `AlignToCluster`, `MoveRelative` |
| **Still to remove** | `i2c_node` and `gpio_latte`, once `rp2040_bridge` replaces them; `ControlPump` with `i2c_node` |
| **Kept** | `can_interface` (now included directly by `full_system.launch.py`), `motion_controller` reduced to the `PurePursuitController` Nav2 plugin, `aruco_localization` with `DetectedTag`, `DetectedTagArray`, `InitPose` (base of the new vision package), TF and map utilities |
| **Next (vision)** | A new package: 2 table tags for the initial pose and the Lighthouse calibration, then box tags during the match |

## 8. Additional proposals

- **Pre-match checklist** in `robot_gui`: actuators, lidar, camera, localization,
  disk, team, recording, and load empty.
- **Fault policy per action:** retry once, skip, disable the face, or stop.
- **Servo protection:** reduce torque while holding, watch temperature during
  the match, and log overloads.
- **Battery-aware checks:** log voltage, since servo speed and pump grip change with it.
- **Timing budget:** compare measured action times with the sim after each test.
- **Replay a fault:** run a failed action from its log on the bench.

## 9. Max's additions

-
