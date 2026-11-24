---
name: avoidance-rviz-test
description: Use this skill to test motion_controller's opponent safety filter (predicted-opponent check against our footprint, the adaptive speed limit; opponent from opponent_node's /opponent/estimate) live in RViz on an empty table - scripted test suite with head-on, diagonal, crossing, docking next to a parked opponent, stop-and-reverse, head-on speed sweep (prediction on/off), hostile (non-braking) opponent and lidar-only cases, plus baseline results. Triggers on requests to test/verify/compare avoidance, collision-avoidance, or "robot and opponent going into each other" behaviour in the simulator.
---

# Avoidance testing in RViz, empty table

Reproduces the exact setup validated in this project for watching/comparing
`motion_controller::PurePursuitController`'s opponent safety filter
(docs/safety_layer.md) against a controlled opponent, with no pick stacks/drop zones cluttering the costmap
or the view. Everything here runs inside the `table_sim_jazzy` container
(see CLAUDE.md for the general Docker workflow).

## Why an empty table

`src/table_sim/config/field_avoidance_test.yaml` is `field_2027.yaml` with
`stacks: []` and `zones: []` (table/box/start_zone kept) - the costmap then
only ever shows the opponent, so avoidance behaviour isn't confounded by the
robot routing around a pick stack. Pass it to the launch file instead of the
default:

```bash
field_file=$(ros2 pkg prefix table_sim)/share/table_sim/config/field_avoidance_test.yaml
# or, since the repo is mounted read/write in the container and this is a
# --symlink-install build, the source path works too:
field_file=/ws/src/table_sim/config/field_avoidance_test.yaml
```

## Launch

Our robot must be driven by **Nav2**, not `goal_driver.py` - `goal_driver`
publishes straight to `/cmd_vel` and bypasses the controller plugin
entirely, so the safety filter never runs. The opponent must be `teleop` -
every other scripted behaviour routes strategically and won't give a clean,
repeatable closing speed.

```bash
docker exec -u ubuntu -d table_sim_jazzy bash -lc '
  cd /ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash && DISPLAY=:1 \
  ros2 launch table_sim sim.launch.py \
    team:=yellow opponent:=teleop opponent_teleop:=true our_robot:=cmd_vel \
    nav2:=true goal_driver:=false rviz:=true panel:=true auto_start:=true rtf:=1.0 \
    field_file:=/ws/src/table_sim/config/field_avoidance_test.yaml \
  > /tmp/sim.log 2>&1'
```

`opponent_teleop:=true` spawns an xterm on the VNC desktop running
`teleop_twist_keyboard` remapped to `/opponent/cmd_vel` - lets you pilot the
opponent by keyboard instead of a scripted `ros2 topic pub`. Only does
anything when `opponent:=teleop`. Kill it between relaunches along with
everything else (`pkill -9 -f teleop_twist_keyboard; pkill -9 -f xterm`) -
it's not covered by the other nodes' pkill patterns below.

Start poses/headings (yellow team, unchanged by the empty field): us at
`(0.25, 1.0)` heading `0` (facing +x); opponent (blue) mirrored at
`(2.75, 1.0)` heading `pi` (facing -x, i.e. toward us). So a positive
`/opponent/cmd_vel` `linear.x` drives it straight at our start.

`nav2:=true` also starts `opponent_node` (from `nav2_sim.launch.py`), the
only opponent source: `/opponent/estimate` for the filter, `/opponent_marker`
for the costmaps. Its `config/opponent.yaml` has `use_beacon: true` (ground
truth `/opponent/odom`); set it to `false` to test the lidar-only chain the
real robot has.

### Three sim configurations (what `suite.sh` expects)

- **default** - the launch above. The sim opponent has its OWN brake
  (`sim.yaml` `opponent.safety_stop_enabled: true`: it scales down its
  closing speed when the edge gap < 0.23 m), so contacts can only come from
  us, and any min gap < 0.23 m means the opponent's brake helped.
- **hostile** - opponent never brakes. Relaunch with a /tmp copy of
  `sim.yaml` (don't edit the repo file):
  ```bash
  docker exec -u ubuntu table_sim_jazzy bash -c 'cp /ws/src/table_sim/config/sim.yaml /tmp/sim_nobrake.yaml && \
    sed -i "s/safety_stop_enabled: true/safety_stop_enabled: false/" /tmp/sim_nobrake.yaml'
  # then the launch above + sim_file:=/tmp/sim_nobrake.yaml
  # check: ros2 param get /table_sim sim_file
  ```
- **lidar** - the real robot's chain (`/scan` clustering, no beacon), on
  top of hostile. `use_beacon` is only read at startup, so restart just
  `opponent_node` (kill its PID first):
  ```bash
  ros2 run adaptive_strategy opponent_node --ros-args -r __node:=opponent_node \
    --params-file /ws/install/adaptive_strategy/share/adaptive_strategy/config/opponent.yaml \
    -p use_sim_time:=true -p use_beacon:=false
  ```
  Note `sim.yaml` `lidar.detect_range: 1.1` (Max lowered it from the
  physical 2.8 m on purpose for avoidance testing): head-on, the opponent
  appears only ~0.8 m edge-to-edge away.

Always go back to **default** when done (plain relaunch) so a later session
doesn't inherit the hostile / lidar-only setup.

RViz already has persistent displays wired up for the markers below
(`src/table_sim/rviz/table_sim.rviz`: `/debug/opponent_prediction` and
`/debug/avoidance_footprint`, plus `/opponent_projection`), all enabled by default - no manual
"Add display" needed, just rebuild `table_sim` after editing that file.

### map_server startup race - check before sending any goal

`lifecycle_manager_localization` sometimes calls `map_server`'s configure
transition before `/clock` is ticking reliably; when that happens
`map_server` sticks on `unconfigured` forever, the global costmap's static
layer never gets a map, and every planner goal fails with `"Costmap timed
out waiting for update"` - silently, with no error that points at the real
cause. Check before relying on any goal:

```bash
docker exec -u ubuntu table_sim_jazzy bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
   ros2 service call /map_server/get_state lifecycle_msgs/srv/GetState "{}"'
```

It can also just be a few seconds late (`unconfigured` right after
"Managed nodes are active", then `active` on its own) - re-check after ~5 s
before forcing it. If the label still isn't `active`, drive it through by hand (both calls return
`success=True` once `/clock` is up, which it will be a few seconds after
launch):

```bash
ros2 service call /map_server/change_state lifecycle_msgs/srv/ChangeState "{transition: {id: 1}}"  # configure
ros2 service call /map_server/change_state lifecycle_msgs/srv/ChangeState "{transition: {id: 3}}"  # activate
```

### Stale processes from an earlier session

`pkill -f sim.launch.py` only kills the launch process, not every node it
spawned, and a `lifecycle_manager`/`sim_panel`/`odom_sim` from hours earlier
can still be running and fight the new launch. Before relaunching, check and
kill explicit PIDs rather than trusting a single pattern:

Kill everything (sim, Nav2, RViz, teleop xterm, opponent_node, test
scripts) in one go - this is also how to **close the sim**:

```bash
docker exec -u ubuntu table_sim_jazzy bash -c 'pids=$(ps aux | grep -E "sim.launch|nav2_sim|sim_node|sim_panel|rviz2|controller_server|planner_server|map_server|lifecycle_manager|bt_navigator|behavior_server|waypoint_follower|odom_sim|robot_state_publisher|opponent_node|teleop_twist_keyboard|xterm|avcase|topic pub|send_goal" | grep -v grep | awk "{print \$2}"); kill -9 $pids 2>/dev/null; sleep 2; ps aux | grep -E "ros2|rviz|xterm|sim_|nav2" | grep -v -E "grep|daemon" | wc -l'   # -> 0
```

Gotchas seen while doing this:
- `pkill -f <pattern>` inside `bash -lc '...<pattern>...'` matches its own
  shell and kills it (exit 143/130). Use the `ps | grep | awk` form above,
  or `pgrep -f "[p]attern"`, and kill by PID.
- After `kill -9`, `ros2 node list` shows every node twice (stale ros2
  daemon cache, not real duplicates): `ros2 daemon stop`, or
  `ros2 node list --no-daemon`.
- Restarting `sim_node` alone makes the sim clock jump back to 0 and
  confuses Nav2 (TF/time) - relaunch everything instead.

### Footprint shape - hexagon, not a triangle

The robot's real footprint (`table_sim/world.py`'s `RobotModel`,
`sim.yaml`'s `robot.face_long_m`/`face_short_m`, default 0.22/0.08) is a
hexagon - an equilateral triangle with each 60deg corner cut off, 3 long
(face) edges alternating with 3 short (corner) edges - not the old bare
triangle. Three real bugs surfaced getting this right, all now fixed but
worth knowing about if something looks wrong again after touching this:

- **`sim_node.py`'s `_robot_prism`** (the "game marker" mesh) was hardcoded
  for exactly 3 vertices (`range(3)`, `% 3`) - for 6 vertices this drew a
  bogus diagonal chord as one "edge" and only capped half the top face. Now
  generalized to `len(v)` vertices.
- **Nav2's footprint topic subscriber is VOLATILE/BEST_EFFORT** (confirmed
  via `ros2 topic info -v /local_costmap/footprint`), while `sim_node`
  published the real footprint only ONCE at startup on a TRANSIENT_LOCAL
  publisher. A volatile reader that connects after that one publish never
  receives it (no late-join replay) - silently, no error either side - so
  the costmap kept its constructor-time default (a circle from
  `robot_radius`). Fixed by republishing on a 1Hz timer
  (`sim_node._publish_footprint`) instead of once.
- **`footprint_padding` (Nav2's `padFootprint()`) distorts this shape
  badly** - it nudges each vertex's x/y independently by
  `padding * sign(x)`/`padding * sign(y)`, not a true polygon offset. Fine
  for the old symmetric triangle, but on the hexagon it produced wildly
  wrong edge lengths (confirmed via `/global_costmap/published_footprint`).
  Both costmaps now run `footprint_padding: 0.0` - the filter measures the
  distance from the opponent to the real (unpadded) footprint polygon and
  adds `avoidance_min_clearance_m` itself.

To sanity-check the footprint is right after any related change, read
`/global_costmap/published_footprint` or `/local_costmap/published_footprint`
directly (PolygonStamped, world-frame) and check edge lengths alternate
0.22/0.08 with all 6 vertices at the same ~0.1553m circumradius - `ros2
topic echo --full-length /global_costmap/published_footprint --once`.

## Toggling parts of the filter (live, no relaunch/rebuild needed)

The filter runs while `local_avoidance_enabled: true` (in both nav2 params
files - leave it on). Each cycle it (1) caps speed near the opponent, then
(2) rejects candidate velocities whose footprint gets within
`opponent_radius_m + avoidance_min_clearance_m + speed-scaled margin` of the
opponent's predicted position within 0.6 s while closing in. Toggle per case:

```bash
ros2 param set /controller_server FollowPath.opponent_prediction_enabled <true|false>   # (2)
ros2 param set /controller_server FollowPath.opponent_speed_limit_enabled <true|false>  # (1)
```

Other tunables worth sweeping live the same way:
`opponent_radius_m`, `avoidance_min_clearance_m`, `opponent_safety_margin_m`,
`opponent_speed_deadband_m_s`, `opponent_speed_full_effect_m_s`,
`avoidance_caution_margin_m`, `opponent_speed_limit_range_m`,
`opponent_speed_limit_min_scale`, `opponent_estimate_timeout_s`.

In RViz, `/debug/opponent_prediction` shows the opponent disks (current and
predicted) and `/debug/avoidance_footprint` the margins around our footprint.

## Running the test cases (scripted)

The runner and suite live next to this file, in `scripts/`. Copy them into
the container (its `/tmp` is wiped on restart) and run there:

```bash
D=.claude/skills/avoidance-rviz-test/scripts
docker cp $D/avcase.py table_sim_jazzy:/tmp/avcase.py
docker cp $D/suite.sh  table_sim_jazzy:/tmp/suite.sh
docker exec -u ubuntu table_sim_jazzy bash /tmp/suite.sh default    # or hostile / lidar (matching sim config!)
```

`avcase.py` (one case; docstring has details) resets/starts the sim, can
pre-position the opponent (`pre=px:py`), sends our `NavigateToPose` goal,
drives the opponent with **world-frame** velocity phases (`t:vx:vy,...`, s
after our goal), and reports min edge gap, contacts, Nav2 status, collision
events and controller loop-rate warnings. Add `-v` for a 0.5 s trace of both
robots - always do that for a case whose numbers look odd, the trace shows
which way we dodged:

```bash
docker exec -u ubuntu table_sim_jazzy bash -lc 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
  python3 /tmp/avcase.py crossing 2.4 1.0 20 "0.3:0:-0.4,4.5:0:0" pre=1.4:1.8 -v'
```

For watching in RViz, run cases one at a time with a pause in between - the
suite runs them back to back. Results vary a lot between runs (several cm of
gap, sometimes contact vs no contact in hostile cases): repeat a case 3-5x
before concluding anything from one run.

### Judging results (Max)

- Contact where **our robot was stopped/braking and the opponent drove into
  us is OK** - the opponent gets disqualified for it. Only contacts where WE
  close in are failures.
- **Fleeing is not a goal** - don't propose escape candidates; the strategy
  brain changes its target when a goal is unreachable.
- What matters: never driving into the opponent, and avoiding early and
  smoothly instead of late / toward where the opponent is heading.

### Test cases

Our start (0.25, 1.0); opponent start (2.75, 1.0). Gap = edge gap,
conservative (centre distance - 2 x circumradius 0.1553 m).

| case | goal | opponent | what it tests |
|---|---|---|---|
| `head_on` | (2.4, 1.0) | -x 0.4 m/s along y=1 | dodge on a shared line |
| `diagonal` | (2.4, 0.3) | 45 deg (-0.3, -0.3) from t=2.4 s, paths meet ~(2.1, 0.4) | converging diagonal; the opponent ends near OUR goal, so it is a waiting case, not a pass-behind case |
| `crossing` | (2.4, 1.0) | pre-positioned at (1.4, 1.8), cuts straight down (0, -0.4) across y=1 | wait / pass behind a crossing opponent |
| `park_near_goal` | (1.5, 1.0) | drives in and parks ~0.45-0.55 m from our goal | docking next to a parked opponent (caution-margin deadlock) |
| `stop_reverse` | (2.4, 1.0) | charges 0.5 m/s, brakes at 2.2 s, backs off 0.4 m/s from 3.2 s | reaction to sudden stop/reverse; it parks back next to our goal, so a final stall is expected |
| `sweep_v*_pred_*` | (2.4, 1.0) | head-on at 0.2/0.4/0.6/0.8 m/s, prediction on, then off | where the filter breaks; value of the prediction |
| `H_*` (hostile) | | diagonal, crossing, head-on 0.6/0.8, opponent never brakes | worst case without the opponent's help |
| `L_*` (lidar) | | head-on 0.4/0.8, crossing, lidar-only estimate | the real robot's chain |

### Baseline (2026-11-17, sim at 50 Hz single-threaded, see below)

| case | min gap (m) | contacts | notes |
|---|---|---|---|
| head_on | 0.21-0.23 | 0 | sidesteps to -y at ~1 m |
| diagonal | -0.004 to 0.12 | 0 | escapes toward the wall (same side the opponent heads for) - the opponent brake helps |
| crossing | 0.15-0.30 | 0 | slows down; earlier runs slid in front of the opponent |
| park_near_goal | 0.15 | 0 | docks in ~4.5 s now; deadlocked 3 cm short before (see open findings) |
| stop_reverse | 0.13-0.17 | 0 | good reaction; stalls at the end (goal blocked, Nav2 never aborts) |
| sweep pred on 0.2/0.4/0.6/0.8 | ~0.18 / 0.19 / 0.09-0.14 / 0.02-0.10 | 0 | |
| sweep pred off 0.2/0.4/0.6/0.8 | ~0.09 / 0.05-0.10 / 0.06 / ~0 | 0-1 at 0.8 | prediction is what keeps 0.8 m/s contact-free |
| H_diagonal | ~0.08 | 0-2 | varies run to run |
| H_crossing | 0.15-0.22 | 0 | |
| H_head_on 0.6 / 0.8 | -0.001 to 0.21 / -0.08 to 0.035 | 0-3 | we stop, the opponent rams (acceptable) |
| L_head_on 0.4 / 0.8 | -0.09 | 1-4 | detection at ~0.8 m gap is too late to sidestep: we stop and get rammed (acceptable) |
| L_crossing | 0.18-0.24 | 0 | |

### Open findings (not fixed)

- **Caution-margin deadlock**: `selectSafeVelocity` adds a flat +0.5 cost to
  any candidate inside `hard_clear + avoidance_caution_margin_m` (0.45 m
  from the opponent centre), even against a parked opponent; near the goal
  the desired speed is tiny, so "stand still" wins and the robot parks a few
  cm short forever. Confirmed live: `avoidance_caution_margin_m: 0` docks.
- **Dodge direction**: in diagonal/crossing the robot tends to escape toward
  the side the opponent is heading for. Tried (2026-11-17): a non-lethal
  "velocity projection" of the opponent in the global costmap
  (`opponent_node` `/opponent_projection` -> `opponent_projection_layer`,
  cost 200, `projection_horizon_s` 1.0) - Max: it did NOT improve diagonal
  or crossing.
- **Blocked goal never aborts**: when the opponent parks on/next to our goal
  Nav2 retries forever; the strategy must time out such goals.

### Manual alternative (one case by hand)

Reset (`/sim/reset` then `/sim/start`), send the goal in the background with
`ros2 action send_goal /navigate_to_pose ...` (`docker exec -d`), drive the
opponent with `ros2 topic pub -r 10 /opponent/cmd_vel geometry_msgs/msg/Twist
"{linear: {x: <vx>}}"` (BODY frame: +x = toward us at start), read
`ros2 topic echo --full-length /sim/score --once` (`robots.*.contacts`,
`events` "robots collided"), then kill the background `send_goal` /
`topic pub` by PID before the next case.

## Braking distance / detection range sanity check

Worth recomputing whenever `max_lin_acc` (`sim.yaml`), `lidar.detect_range`
or the lidar rate change. For two
robots closing head-on at 1 m/s each (2 m/s combined) with the physics-limit
deceleration (`max_lin_acc: 1.5 m/s^2` for both, combined 3 m/s^2):

- Braking distance: `2^2 / (2*3) = 0.67m`.
- Reaction/staleness distance: the filter moves `/opponent/estimate` forward
  by its age, so what is left is the velocity error over one lidar period
  plus one control period (~0.1 + 0.05 s): ~0.3 m at 2 m/s in the worst case
  of a sudden change of direction.
- Total worst case: `~0.67 + 0.2 = ~0.87m`, plus margin
  (`opponent_radius_m + opponent_safety_margin_m + min_gap ~= 0.2m`) if you
  don't want to stop at bare skin contact -> want `lidar.detect_range`
  comfortably above ~1.1m.

Also check the controller's loop rate during a run - `controller_server`
logs `Control loop missed its desired rate of 20.0000 Hz. Current loop rate
is X Hz`. How to read it (Jazzy `controller_server` uses `rclcpp::WallRate`):
the warning means a real wall-clock overrun of the 50 ms schedule, but the
printed "X Hz" is computed from SIM time, so with `/clock` ticking in steps
it shows quantised junk (10 / 5 / 3.33 / inf at 10 Hz clock; 25 / 12.5 / inf
at 50 Hz). Count warnings per case (`avcase.py` does), don't trust X.

History of the causes, all fixed:
- `motion_controller` built without `CMAKE_BUILD_TYPE` (no optimisation) -
  now defaults to Release (check `grep CMAKE_BUILD_TYPE
  build/motion_controller/CMakeCache.txt`; rebuild with a clean
  `build/motion_controller` if in doubt).
- `selectSafeVelocity` scanned costmap cells per candidate step - now one
  point-to-polygon distance per step, 27 + brake candidates.
- **`sim_node` (2026-11-17)**: `sim.launch.py` ran it at `rate: 10.0` on a
  `MultiThreadedExecutor`; rclpy's MT executor busy-spins its main thread
  (profiled with cProfile: ~1M `Waitable.__add__`/`can_execute` calls, sim
  logic only 0.3 s) at 85-110 % CPU during a run, so `/clock`, `/odom` and TF
  arrived at ~8.7 Hz in bursts (0.24 s gaps) and the 20 Hz controller saw a
  new pose only every other cycle. Now: `SingleThreadedExecutor`, the tick
  in its own thread (`_tick_loop`), `/face_tool` `_execute` is a coroutine
  awaiting a Future the tick thread resolves, and `rate: 50.0`. Measured:
  sim_node 26 % CPU, `/clock` 46 Hz, `/odom` 43 Hz, jitter 15 ms.

Still open: 5-25 warnings per case remain, although `controller_server`
uses ~10 % CPU (control thread < 3 %) and the plugin has no blocking TF /
costmap waits. Suspect: late thread wake-ups in the Docker VM, where RViz
(software rendering) takes 80-113 % CPU - not yet confirmed (planned test:
same cases with RViz killed vs running, plus a `time.sleep(0.01)` overshoot
probe).

Profiling in this container: `py-spy` is installed but can't attach (no
`SYS_PTRACE`); run the node under `python3 -m cProfile -o out.prof <its
console script> --ros-args ...` instead (copy its args from
`/proc/<pid>/cmdline`; stop with SIGINT to get the profile written). Note
cProfile only sees the main thread.

## Cleanup

```bash
pkill -9 -f "action send_goal"; pkill -9 -f "topic pub"
ros2 service call /sim/reset std_srvs/srv/Trigger "{}"
ros2 service call /sim/start std_srvs/srv/Trigger "{}"
ros2 param set /controller_server FollowPath.opponent_prediction_enabled true
ros2 param set /controller_server FollowPath.opponent_speed_limit_enabled true
ros2 param set /controller_server FollowPath.avoidance_caution_margin_m 0.15
```

Leave the sim reset to init pose with both toggles back to `true` (the
default) and `avoidance_caution_margin_m` back to 0.15 if you changed it, so
a later session doesn't silently inherit a disabled safety mechanism. After
a hostile / lidar session, relaunch in the default configuration. To close
the sim, use the kill-everything command in "Stale processes" (a plain
`pkill -f sim.launch.py` leaves nodes behind).
