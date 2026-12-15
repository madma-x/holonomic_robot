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

## Strategy gaps (door fallback, free boxes)

Details in [face0_pick_and_load_plan.md](face0_pick_and_load_plan.md), section "Door fallback and free
boxes status". To fix:

| # | Gap | Where |
|---|---|---|
| G12 | Plan potential ignores the `requires_dropped_unless_late` rule | `planner._unlockable_circles` |
| G13 | Automatic steal back-out (`steal_backout_clear_m` 0.5, computed from the castle polygon) never seen in a match: the last seeds did not steal. Test against `mirror` | `core._steal_backout_len` |
| G14 | 1-3 robot contacts per match since the docking relax / hold-line changes; not located | sim recording + `table_sim.track_check` |
| G15 | Race test tuning (`race_cost` 6, `race_margin_s` 1, `race_horizon_s` 8, opponent speed prior 0.6 m/s): once sent the robot home early when 4 stacks lost the race at once | `planner_brain._race_etas`, `plan_state._apply` |
| G16 | With the P1 load in hand the planner sometimes builds the door instead of towers + a steal for the door (65 instead of 83 on seed 1888971727) | planner values |
| G17 | Root cause of the 'no goal sent' stall (rejected NavigateToPose) only inferred; resend now added - look for 'goal not accepted' in logs | `strategy_node._on_nav_response` |
| G18 | 'evacuate: robot centre inside a blocked cell' after most picks near the table edges | `strategy_node._evac_point`, pick back-out |
| G19 | Back-out after Y2 stuck with the opponent in the way (twice) | `core` back-out |
| G20 | Steal-blocker exemption (`scen_exempt`) and the 'not at our stack once at the approach point' rules never checked against a recording | `planner_brain` |

Fixed on 2026-12-15 (kept for the record): G8 P5/P6 docking with the opponent on the far side (controller
dock relax + hold line), G10/G11 steal look triggered and its params in `strategy.yaml`, G6 removed with
the rules brain.

**Sim / Nav2 notes (2026-12-15):**
- The costmap layer marked itself 'not current' on every marker message: controller at ~4 Hz and
  'Costmap timed out' aborts. Fixed in `custom_objects_layer.cpp` (also used on the robot).
- Nav2 bringup can stall at 'Configuring bt_navigator' (global costmap stays inactive, robot never moves,
  reset does not clear it). After every launch check `ros2 lifecycle get` on map_server, controller_server,
  planner_server, behavior_server, bt_navigator.
- The sim opponent varies per match (`opponent:=any`, `seed: -1`); replay one with `opponent_seed:=N`
  (seed in the sim log and `/sim/score`).
- `.wt_head/` is a git worktree of commit 22841e1 used for a comparison run; remove with
  `git worktree remove .wt_head`.

Sim matches of 2026-12-15 and the rule changes they led to: [face0_pick_and_load_plan.md](face0_pick_and_load_plan.md),
"Fixes from the RViz sim matches".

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
  `test_bans::test_parked_at_home_replans_and_switches_away` fails on some runs: the
  search, run from home, keeps "stay home" (P(>=50) = 0). It failed before this work too.
- **Door fallback and free boxes:** unit-tested only, never run in a headless or RViz match.
- **`rp2040_bridge` CPU:** about 12 % in the container, to measure on the Iota.
- **Small-robot detection** (VL53L8CX after 85 s): Max's later work, out of
  the current plans.
