# Opponent safety layer

One node knows where the opponent is. One controller drives every move and
filters every command against it, so coarse legs and docking react to the
opponent the same way.

```
 /scan ──► opponent_node ──► /opponent/estimate ──┬──► controller_server (PurePursuitController)
                  │          (pos, vel, stamp)     │      safety filter ──► /cmd_vel
                  │                                └──► strategy_node (bans, replans: slow decisions)
                  └──► /opponent_marker ──► costmaps (planner_server plans around it)

 strategy_node ── NavigateToPose ──► bt_navigator ──► planner ──► FollowPath ─┐
               └─ FollowPath (straight path, no planner) ─────────────────────┴─► controller_server
```

## opponent_node (`adaptive_strategy/opponent_node.py`)

- Input: `/scan` (mast lidar, only sees the opponent's mast) + TF, or an
  external beacon (`use_beacon`, sim: `/opponent/odom`).
- Uses `OpponentTracker` (same class as the headless brain): clusters the
  hits, smoothed velocity, growing uncertainty when unseen.
- Output on every scan:
  - `/opponent/estimate` (`nav_msgs/Odometry`, frame `map`): position,
    velocity, `covariance[0]` = sigma², `header.stamp` = last sighting.
  - `/opponent_marker`: the opponent square for the costmaps while seen
    within `marker_hold_s`.
- Settings: `adaptive_strategy/config/opponent.yaml`. Launched with Nav2:
  `table_sim/launch/nav2_sim.launch.py` (sim, `use_beacon` from the yaml) and
  `robot_application/launch/full_system.launch.py` / `nav2_odom_only.launch.py`
  (robot, `use_beacon: false`, lidar only).

## One controller for every move

| move | how the strategy sends it | goal checker |
|---|---|---|
| coarse leg (to the approach point) | `NavigateToPose` (planner + BT) | `goal_checker` (0.015 m / 0.03 rad; the strategy switches to the dock at 8 cm, before it matters) |
| final dock, back-out, evacuation, verify turn | `FollowPath` with a straight path, no planner | same checker |

Handover coarse leg → dock, without stopping: `strategy_node` sends the
`FollowPath` goal first. `controller_server` takes it as a preemption
(`setPlan` keeps the current speed, no zero velocity). On the first feedback
of that goal (it is now the active one) `strategy_node` cancels
`NavigateToPose`, so the BT stops re-sending its own path. Cancelling first
would make the controller publish zero velocity and drop the new goal.

The dock pose changes only when the circle-zone slot changes (one ~11 cm
sideways jump): the strategy then re-sends `FollowPath`, again a preemption.

## Safety filter (in `PurePursuitController::selectSafeVelocity`)

Every control cycle (20 Hz), for coarse legs and docking alike:

1. **Estimate.** Take `/opponent/estimate`; ignore it if older than
   `opponent_estimate_timeout_s` (0.5 s); move it forward by its age.
2. **Speed cap.** Gap = distance from the opponent centre to our outline −
   `opponent_radius_m`. Max speed goes from 100 % at
   `opponent_speed_limit_range_m` (0.8 m) of gap to 35 % at contact.
3. **Candidates.** Velocities around the desired one, reachable in one cycle,
   plus "brake at max deceleration". Each is simulated
   `avoidance_prediction_horizon_s` (0.6 s) ahead. Rejected if the opponent's
   predicted position comes within `opponent_radius_m +
   avoidance_min_clearance_m + speed-scaled safety margin` of our outline
   (boxes included) **and** the step closes in. Moving away is always allowed.
4. **Pick** the remaining candidate closest to the desired command, smooth,
   with the most clearance (a sidestep beats braking on the opponent's line).
   None left: brake.

Enabled with `local_avoidance_enabled: true` in both
`table_sim/config/nav2_params_sim.yaml` (sim) and
`robot_application/config/nav2_params.yaml` (real robot, a copy of the sim
file with `use_sim_time: False`).

## Headless

No ROS, no Nav2: `StrategyCore._goto` still drives directly and
`_avoid_scale` is its simple model of the filter (gap-based slow / stop).
