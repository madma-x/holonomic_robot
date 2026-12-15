# Open points and placeholders

Everything that still holds a guessed value or waits for a decision, as of
2026-12-15. Replace a value, then delete its line. Plans and context:
[actuator_actions_plan.md](actuator_actions_plan.md),
[face0_pick_and_load_plan.md](face0_pick_and_load_plan.md).

## Hardware values to measure or wire

| What | Where | Current value |
|---|---|---|
| Feetech IDs (7 servos) | `robot_actuators/config/actuators.yaml` | Dummy 1-7 |
| Every pose angle (elevators, flipper, grippers) | `actuators.yaml` | Examples, to set with `actuator_jog` |
| Grip current threshold | `actuators.yaml` `min_grip_current_ma` | 200 mA |
| Servo torque limits, tolerances, timeouts | `actuators.yaml` | 70 % / 50 %, 2-3°, 1.0-1.5 s |
| Pump and PWM settle times | `actuators.yaml` | Pumps 0.15 s on / 0.20 s off, arms 0.30 s |
| Pump → MCP23017 port/pin | `rp2040_bridge/config/bridge.yaml` `pump_pins` | Dummy A0, A1, A2 |
| PWM pulse range per channel | `bridge.yaml` `pwm_pulse_us` | 500-2500 µs |
| RP2040 I2C pins | `firmware/rp2040_bridge/src/board_config.h` | i2c0, SDA GP4, SCL GP5 |
| Actuator-power sense pin | `board_config.h` | GP26, high = power on |
| Lighthouse photodiode pins | `board_config.h` | GP6-9 |
| Start cord pin and level | `bridge.yaml` | GP28, pulled = 1 |
| Vertical slot → pump | `face_tool_logic.py` | Slot 0/1/2 = pump 1/2/3 |
| Faces at 0°, 120°, 240° from +x | `sim.yaml`, `scenario.py`, `post_match.py` | To confirm on the robot |
| Half-table wall position (D20) | Test scenarios `half_table.wall_x` | x = 1.56 m |

## Values to tune on the table

| What | Where | Current value |
|---|---|---|
| Door lid drive (step 7) | `face_tool_node` params, `test_matches/door_y5.yaml` | Forward 0.03 m, lateral 0.02 m |
| Door back-out (step 9) | `face_tool_node` `door_back_out_m` | 0.15 m |
| Distance before the automatic flip back | `face_tool_node` `flip_back_min_move_m` | 0.10 m |
| Post-match settle, end margin, zone margin | `post_match_node` | 0.5 s, 1.0 s, 0 m |
| Software safety timeout | `feetech_node`, `action_engine` | 2 s |
| Action durations used by the sim and strategy | `table_sim/config/sim.yaml` | Sim guesses, replace with measured times |

## Decisions waiting for Max

| # | Question | Current behaviour |
|---|---|---|
| D6 | Which faces can work at the same time (power budget)? | All, limited only by shared actuators |
| D11 | Do golden egg and ball launcher run in parallel? | Sequential, both skipped until defined |
| — | Golden egg and ball launcher actuators | Not defined. `post_match_node` skips them |
| — | Link loss with the RP2040: should a USB glitch abort jobs and stow everything (which releases the pumps)? | Yes after 2 s without `/safety_state` |
| — | Should `/face_tool` refuse goals outside a match? | No, it works on the bench |
| — | A face marked `suspect` stays so until a reset or `set_load` | Sticky |
| — | Sensor node: `odom_seq` source, final CAN IDs, holding thresholds `N_COVER`/`N_FREE`, which face does the holding detection, own-zone polygon vs `castle` (bitrate settled: 1 Mbit/s) | See [face0_pick_and_load_plan.md](face0_pick_and_load_plan.md) §7 |
| — | No pump-elevator raise after a face 0 pick: confirm with real boxes | Elevator stays at pick height until a flip |
| G3 | Door load below 3, a stack of 3 exists, no usable discard dock: what to do with the short load? | Policy returns KEEP: the door is given up or the robot waits |
| G5 | `PlannerBrain` allows the 2-box pile in the last `short_pile_late_s` (20 s) even while boxes remain: keep or remove? | Kept (added without being asked) |

## Strategy gaps (door fallback, free boxes)

Details in [face0_pick_and_load_plan.md](face0_pick_and_load_plan.md), section "Door fallback and free
boxes status". To fix:

| # | Gap | Where |
|---|---|---|
| G1 | All 4 towers not preferred; YC4 rarely reached | `core.py` `_short_door_load`, planner tower value / `tower_partial_cost` |
| G2 | Tower fallback all or nothing (2 boxes, 1 free circle → no tower) | `fallback_policy.door_fallback` |
| G4 | A last single box is ignored (0.15 m rule, planner skips free boxes in the last 25 s) | `fallback_policy.free_box_worth`, `planner_brain._loose_box` |
| G6 | Short pile in Y5 never run (final-zone code) | `core.py` SHORT_PILE branch |
| G7 | Rules brain's tower fallback ignores the YC drop rules | `core.py` `_short_door_load` |

## Not built or not verified yet

- **Real hardware:** nothing has run on a real servo, pump, RP2040 or the
  table. The order is to flash the firmware, test each output with
  `actuator_jog` and `action_run`, run Check Actuators, then the half-table scenarios.
- **Firmware:** never flashed. Lighthouse capture and solver (core 1) are not started.
  Fusing the Lighthouse pose with odometry is a separate task.
- **Removing old drivers:** remove `i2c_node`, `gpio_latte` and `ControlPump`, and
  add `rp2040_bridge` to `full_system.launch.py`, once the firmware works on the board.
- **Vision:** the new package (2 table tags for the initial pose and Lighthouse
  calibration, box tags during the match) is not started. `aruco_localization` is
  its starting point.
- **GUI window:** never opened, because the container has no PySide6. The ROS side is tested.
- **Door drives in `/face_tool`:** never run under Nav2. Only tested with the
  drives switched off.
- **Sim post-match phase:** the sim still ends at 85 s, and its door is the
  posts + lid model.
- **Strategy tests:** 3 `adaptive_strategy` tests fail in `test_plan_state`
  (random walks, rules guard, regrip model). They fail without this work too.
- **Door fallback and free boxes:** unit-tested only, never run in a headless or RViz match.
- **`rp2040_bridge` CPU:** about 12 % in the container, to measure on the Iota.
- **Small-robot detection** (VL53L8CX after 85 s): Max's later work, out of
  the current plans.
