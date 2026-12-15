# robot_application

Bringup of the real robot: launch files, Nav2 configuration, maps, and the
match clock (`game_state_manager`).

The match strategy lives in `adaptive_strategy`, actuators in `robot_actuators`
and `feetech_node`, match logs in `match_recorder`. Last season's mission stack
(`task_planner`, `mission_executor`, arm sequences) was removed; it is still in
the git history.

## Launch

```bash
ros2 launch robot_application full_system.launch.py
```

Starts the robot model, Nav2, lidar, CAN, the start cord, `game_state_manager`,
the actuators (`feetech_node`, `action_engine`) and `match_recorder`.

## game_state_manager

| Interface | Type | Meaning |
|---|---|---|
| `/game/match_active` | `std_msgs/Bool` | true while the match clock runs |
| `/game/time_remaining` | `std_msgs/Float32` | seconds left |
| `/game/phase`, `/game/score` | `String`, `Int32` | phase name, score |
| `/game/start_match`, `/game/stop_match`, `/game/reset_match` | `Trigger` | match control |
| `/game/reset_pose` | `Trigger` | publish the team's initial pose on `/initialpose` |

Parameters are in `config/robot_application.yaml`.

## Other nodes

`odom_to_base_tf_broadcaster`, `static_joint_publisher`, `custom_objects_initializer`,
`environment_markers`, `floor_image_publisher`, `map_generator`,
`particle_cloud_converter`, `odom_theta_monitor`.
