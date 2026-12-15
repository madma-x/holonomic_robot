# CLAUDE.md – holonomic_robot

ROS 2 workspace of our Eurobot / Coupe de France robot (season 2027,
"The legend of Camelot"). Read this first; it is the shared context between
Max and Claude.

## How to work here

- **ROS 2 is NOT installed on the Mac.** Everything ROS (build, run, `ros2 ...`)
  happens in the Docker container **`table_sim_jazzy`** (ROS 2 Jazzy, user
  `ubuntu`, VNC desktop where RViz and the sim panel are shown).
  - Run commands with: `docker exec -u ubuntu table_sim_jazzy bash -lc '<cmd>'`
  - Always source first: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`
  - Find where this repo is mounted: `docker inspect table_sim_jazzy --format '{{json .Mounts}}'`
    and `cd` there before `colcon build`.
  - If the container is stopped: `docker start table_sim_jazzy`.
- Edit files on the Mac (the repo is mounted in the container); build in the container:
  ```bash
  colcon build --symlink-install --packages-select table_sim_interfaces table_sim holonomic_robot_description
  ```
- Long-running launches (sim, RViz): start them in the background inside the
  container (`nohup ... > /tmp/sim.log 2>&1 &`) and read the log, so your
  shell is not blocked. Kill with `pkill -f sim_node` etc.
- The real robot stack (`robot_application`, `can_interface`, `aruco_*`, …)
  needs hardware (CAN, serial, camera). Do not launch it in the container and
  do not change it unless asked. Exception: **`motion_controller`** (the
  `PurePursuitController` Nav2 plugin) is shared by both the sim
  (`table_sim/config/nav2_params_sim.yaml`) and the real robot
  (`robot_application/config/nav2_params.yaml`, a copy of the sim file with
  `use_sim_time: False` - tune in the sim file first, keep both in sync) -
  it's fine to build/test/edit via the sim.
- Git: work on branch **`feature/table-sim-2027`**. Commit only when Max asks.
  Don't commit `__pycache__/`, `build/`, `install/`, `log/`, `.claude/`.
- Max validates step by step: show results (what you ran, what you saw)
  before moving on to the next feature.

## Robot

- Holonomic, 3 omni wheels, **truncated-triangle (hexagon) footprint**: 3 long
  "face" edges (`face_long_m = 0.22`) alternating with 3 short corner edges
  (`face_short_m = 0.08`) - not a bare equilateral triangle. See
  `table_sim/geometry.py` (`polygon_from_truncated_triangle`,
  `truncated_triangle_apothem`/`_circumradius`).
- Each face holds **3 boxes** (as a stack). Faces assumed at 0°, 120°, 240°
  from +x of `base_footprint` (face 0 = +x) – **to confirm** on the real robot.
- 2D lidar SL C1 **on a mast**: only sees the other robot (its mast, min 7 cm
  dia.), ~2.8 m (computed from angular resolution needing >=2 beam hits).
- Camera on face 0 (front), 160° HFOV, 720p global shutter, 15 fps: reads
  8×8 cm ArUco tags on all 4 box faces, ~2.5 m max range (computed for a
  reliable decode) - used to check pick-stack occupancy while driving by.
- Frames: `map -> odom -> base_footprint -> base_link -> base_scan`
  (`base_scan` yawed by π in `holonomic_robot_description/urdf/holonomic_robot.urdf`).
- Motion command: `/cmd_vel` (`geometry_msgs/Twist`, body frame: vx, vy, wz).

## Game (Eurobot 2027)

- Table 3000 × 2000 mm. Map frame: origin at the yellow-end corner,
  x along the 3 m length (yellow x≈0, blue x≈3), y along the 2 m width.
- Match **100 s**, two robots. Tasks end at **85 s** (small robots come out): the
  sim and the strategy play 85 s; on the robot 85-100 s is the post-match phase
  (egg, launcher in the start zone, release all), pumps off at 100 s. Yellow starts in the square x 0–0.5, y 0.75–1.25;
  blue mirrored (x → 3 − x). **The robot must end inside its zone.**
- Boxes **320 × 110 × 110 mm**.
- **10 pick stacks of 3 boxes** (IDs **P1–P10**): 4 along each long edge, 2 in
  the centre at x = 1.5 m (y 0.5 and 1.5).
- **Drop zones per team:** rectangles **Y1–Y5** / **B1–B5** and circles
  **YC1–YC4** (1 vertical box each, needs a flip; YC4 is in play).
- Carrying capacity **9 boxes** (3 faces × 3).
- **Scoring (Max):** one construction per zone. Wall (stack of 3 horizontal)
  = 3 + 5 = 8. Tower (1 vertical box in YC) = 1 + 5 = 6. Door (one per match,
  any of Y1–Y5, built with the flip face) = 23 total. 1 point per box. Extra boxes in an already-built zone
  = +1 each only. Implemented in `world.py score()` (`zone_kind` per zone,
  `field_2027.yaml scoring:` box 1 / wall_bonus 5 / tower_bonus 5 / door_bonus 20,
  `zone_max_boxes` 6). Tests: `src/table_sim/test/test_scoring.py`.
- **Drop constraints:** Y1 first → Y3 next with no pick in between (or Y2 → Y4).
  YC1 needs Y1 + Y3 dropped and P1 picked. YC4 needs Y2 + Y4 dropped and P2
  picked. Y5 is the last drop, made from inside the castle, then park.
- Strategy goal: a **search-based** planner. The rule-based brain was built for
  testing. See [docs/opponent_aware_planner.md](docs/opponent_aware_planner.md).

## Simulator: `src/table_sim` + `src/table_sim_interfaces`

Light 2D simulation displayed in RViz (no Gazebo, no box physics on purpose:
stacks and piles are single objects with a box count; only robots collide).

| file | role |
|---|---|
| `config/field_2027.yaml` | table layout: stacks, zones, start zone, box size, scoring |
| `config/sim.yaml` | robot size/limits, gripper timings, lidar, opponent |
| `table_sim/world.py` | world model, match clock, collisions, lidar raycast, camera FOV check, score (no ROS) |
| `table_sim/field.py` | layout loader, IDs, pick/drop robot poses (no ROS) |
| `table_sim/opponents.py` | scripted opponents: mirror, greedy, raider, center_first, random, blocker, idle, teleop |
| `table_sim/sim_node.py` | ROS node: `/cmd_vel` in; `/sim/true_odom` (→ `odom_sim` → `/odom`), `/scan`, `/camera/detections`, `/joint_states`, `/clock` out; action `/face_tool`; services `/sim/start`, `/sim/reset`, `/game/start_match`; markers `/sim/table`, `/sim/markers`; JSON state `/sim/score`. Gives no opponent information to Nav2 (`opponent_node` does, like on the robot); `/opponent/odom` is ground truth for the optional beacon only |
| `table_sim/sim_panel.py` | Tk match panel window (score, clock, P/Y/B counts, events, start/reset, pick/drop buttons) |
| `table_sim/goal_driver.py` | click "2D Goal Pose" in RViz to drive our robot |
| `table_sim/headless.py` | many matches without ROS, `--video out.mp4` |
| `meshes/table_2027.dae/.png` | textured table floor for RViz |
| `launch/sim.launch.py` | args: `team`, `opponent`, `our_robot` (`cmd_vel` / `scripted:<behaviour>`), `goal_driver`, `panel`, `rviz`, `rtf`, `auto_start`, `nav2` |
| `launch/nav2_sim.launch.py` | Nav2 with `nav2_params_sim.yaml` + `opponent_node` (included by `strategy.launch.py`, or `sim.launch.py nav2:=true`) |

Keep `world.py`, `field.py`, `geometry.py`, `gridplan.py` free of ROS imports
(they also run headless).

`motion_controller::PurePursuitController` (the Nav2 controller plugin both
sim and real use) drives **every** move of our robot - coarse legs (from the
BT) and the strategy's final dock / back-out (`FollowPath` goals). It has:
- a terminal **docking stage**: inside `docking_distance` (0.3 m) of the goal
  it steers along the approach line derived from the plan's last
  `docking_lookback_dist` (0.4 m), correcting side error with `k_lateral`;
- the **opponent safety filter** (`selectSafeVelocity`, see
  [docs/safety_layer.md](docs/safety_layer.md)): opponent from
  `/opponent/estimate` moved forward by its age; speed cap near it; candidate
  velocities simulated 0.6 s ahead and rejected if our footprint gets too
  close to the opponent's predicted position while closing in (moving away
  always allowed). Enabled by `local_avoidance_enabled: true` in both params
  files. No costmap cells are used for the opponent any more.

Run:
```bash
ros2 launch table_sim sim.launch.py                                   # drive with 2D Goal Pose
ros2 launch table_sim sim.launch.py our_robot:=scripted:mirror opponent:=raider
ros2 action send_goal /face_tool table_sim_interfaces/action/FaceTool "{face: 0, mode: 0}"   # 0 pick, 1 drop
ros2 topic echo /sim/score --once
```

See also the **`sim-match-launch`** skill for the three ways to run a full
scored match (headless no-ROS, full RViz session, or manual launch).

## Strategy: `src/adaptive_strategy`

Sensor-realistic match strategy (last season's `task_planner` / `mission_executor`
stack was removed on 2026-11-24; actuators and match logs: see
[docs/actuator_actions_plan.md](docs/actuator_actions_plan.md)). `strategy_node` never reads ground truth (no `/opponent/odom`, no
`/sim/score`) - only what the real robot will have: the map pose (TF),
`/opponent/estimate`, `/camera/detections`, `/face_tool` (sim-only for now -
the real robot has no equivalent action yet, see `robot_actuators`),
`/game/time_remaining`, `/game/match_active`. It never drives the wheels:
coarse legs are `NavigateToPose`, direct moves (dock, back-out, evacuation,
verify turn) are `FollowPath` goals (straight path; Nav2 has one precise goal checker, 0.015 m / 0.03 rad - a second checker breaks the default BT, which sends an empty checker id) to
the same controller. Handover: `FollowPath` first (preemption, speed kept),
`NavigateToPose` cancelled on its first feedback.

| file | role |
|---|---|
| `adaptive_strategy/core.py` | `StrategyCore` (the brain): `Observation`/`Command` dataclasses, pick/drop/go-home state machine, utility-based target scoring, flip/vertical-slot tracking for circle zones (own belief of `vertical_slots` per face, mirrors `world.py`'s ground truth without reading it). No ROS imports - runs under `table_sim/headless.py --brain adaptive_strategy.core:StrategyCore` for fast iteration (no Docker needed, even on the Mac host). |
| `adaptive_strategy/belief.py` | `StackBelief`: our own occupancy belief (camera sighting > our own pick result > time-decayed prior), decay rate higher for enemy-side stacks - this is what makes "steal enemy stacks early, play safe late" fall out of one utility score instead of a hardcoded match-phase rule. Pick order is Max's fixed `pick_sequence` (not reordered by distance), with a semi-modular exception: if the due stack is in `contested_hi_group` and the opponent looks headed there, swap to a `contested_lo_group` alternative (params not yet set in `strategy.yaml` - currently a no-op until configured). Drop-zone fill order = `drop_sequence`/lowest-numbered not-yet-full zone. |
| `adaptive_strategy/opponent_tracker.py` | `OpponentTracker`: clusters lidar hits into one position estimate, smoothed velocity, `age` since the last sighting (use `recent()`, not `visible`: the lidar is slower than the tick). Headless feeds it scans; in ROS it takes `opponent_node`'s estimate (`Observation.opp_est`). |
| `adaptive_strategy/opponent_node.py` | The single opponent source (sim and robot): `/scan` (or beacon `/opponent/odom` if `use_beacon`) → `/opponent/estimate` (Odometry, stamp = last sighting) for the controller's safety filter and the strategy, `/opponent_marker` for the costmaps. Settings `config/opponent.yaml`. |
| `adaptive_strategy/strategy_node.py` | ROS2 wrapper - current pose via `map -> base_footprint` TF, sends `NavigateToPose` / `FollowPath` / `/face_tool`; publishes the loaded footprint and `/strategy/belief_objects` for the costmaps. |
| `launch/strategy.launch.py`, `config/strategy.yaml` | run alongside `sim.launch.py goal_driver:=false` (includes `nav2_sim.launch.py`, so not `nav2:=true` too), tunable weights. `core.py`'s `_avoid_scale` is only the headless model of the controller's safety filter. |

The flip/door mechanic (vertical boxes into circle zones) is implemented:
`core.py` tracks which of the 3 fixed vertical slots are occupied per face
and re-resolves the live target slot every tick against the calibrated
circle-zone dock pose (`_dock_spot`/`_next_slot`) so the footprint/costmap
tracks the real box, not just the zone centre.

Run: `ros2 launch table_sim sim.launch.py goal_driver:=false` then
`ros2 launch adaptive_strategy strategy.launch.py`. Fast iteration without
ROS: `python3 -m table_sim.headless --brain adaptive_strategy.core:StrategyCore --opponent all --runs 3`.

## Real robot target architecture

See the node map artifact and [docs/safety_layer.md](docs/safety_layer.md).
Hardware: LattePanda Iota (USB only: camera, SL C1 lidar, USB–CAN adapter,
Feetech servo controller); its RP2040 does I2C (PCA9685 servos, MCP23017
pumps), the safety button, the start cord and the Lighthouse V2 photodiodes
(planned `rp2040_bridge` node). `can_node` drives the 3 closed-loop steppers
and reads the optical-flow movement tracker (`/odom`). `aruco_localization`'s
`aruco_node` (camera → tag poses, `~/init_pose` from 2 table tags) replaces
the old localization/tag-manager pair; stack detection from aligned tags is
to do: [docs/aruco_stack_detection.md](docs/aruco_stack_detection.md).

## Status / next steps

1. ✅ Sim runs in the container, RViz shows the table.
2. ✅ Validated with Max: text markers, match panel, diagonal zone position,
   door/flip mechanic, camera + lidar ranges computed from real specs.
3. ✅ Adaptive strategy package (`src/adaptive_strategy`) - picks, drops,
   flips/drops into circle zones, reacts to the opponent within lidar range.
   It used to park 14/14 headless, but **the 2026-11-05 headless baseline parks
   0/21**: it stalls after Y1/Y3 with 9 boxes carried (see the doc's Baseline
   section).
4. ✅ Corrected robot footprint from a bare equilateral triangle to the real
   truncated-triangle hexagon (`face_long_m`/`face_short_m`), which every
   pick/drop standoff and opponent-clearance radius is derived from.
5. ✅ `motion_controller`'s pure-pursuit controller got a terminal docking
   stage (fixed approach-axis steering near the goal) to stop sim robots
   overshooting the docking line with carried-over side velocity.
6. ✅ Opponent safety layer (2026-11-17, built, not yet validated in a match):
   `opponent_node` single source, safety filter in `PurePursuitController`
   for coarse legs and docking, docking through `FollowPath`, real Nav2
   params = copy of the sim's, safety filter enabled on the real robot.
7. Next: the search-based planner, phases 0–7 in
   [docs/opponent_aware_planner.md](docs/opponent_aware_planner.md). It starts
   with Phase 0: real scoring in `world.py`, YC4 back in, fix the baseline stall
   (the Y5 inside-castle dock pose is already set). Kickoff prompt:
   [docs/planner_kickoff_prompt.md](docs/planner_kickoff_prompt.md).
