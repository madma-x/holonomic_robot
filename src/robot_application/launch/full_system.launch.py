#!/usr/bin/env python3
"""
Full system launch: Nav2 odom-only base + robot application nodes.
Includes robot model, localization, Nav2 stack, sensors (lidar, CAN), and application logic.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get package directories
    bringup_dir = get_package_share_directory('robot_application')
    description_dir = get_package_share_directory('holonomic_robot_description')
    app_dir = get_package_share_directory('robot_application')
    gui_dir = get_package_share_directory('robot_gui')

    # File paths
    urdf_file = os.path.join(description_dir, 'urdf', 'holonomic_robot.urdf')
    rviz_config = os.path.join(description_dir, 'rviz', 'robot_view.rviz')
    gui_config = os.path.join(gui_dir, 'config', 'gui_config.yaml')
    nav2_params = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')
    custom_objects_init_params = os.path.join(bringup_dir, 'config', 'custom_objects_init.yaml')
    map_file = os.path.join(bringup_dir, 'maps', 'map_cdf_no_obstacle.yaml')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    use_sim_time = LaunchConfiguration('use_sim_time')

    can_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('can_interface'),
                'launch',
                'can_bridge.launch.py',
            ])
        )
    )

    # Table tags -> initial pose (to be replaced by the new vision package).
    aruco_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('aruco_localization'),
                'launch',
                'aruco_localization.launch.py',
            ])
        )
    )

    sensor_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('sensor_node_bridge'),
                'launch',
                'sensor_node_bridge.launch.py',
            ])
        )
    )

    gpio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('gpio_latte'),
                'launch',
                'gpio_manager.launch.py',
            ])
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # ── Robot model ──────────────────────────────────────────────────────
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time
            }]
        ),

        Node(
            package='robot_application',
            executable='static_joint_publisher',
            name='static_joint_publisher',
            output='screen'
        ),

        # ── odom→base_footprint TF (derived from hardware /odom topic) ────────
        Node(
            package='robot_application',
            executable='odom_to_base_tf_broadcaster',
            name='odom_to_base_tf_broadcaster',
            output='screen',
            parameters=[{
                'odom_topic': '/odom',
                'parent_frame': 'odom',
                'child_frame': 'base_footprint',
                'use_odom_stamp': False,
            }]
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_odom_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
        ),

        Node(
            package='robot_application',
            executable='custom_objects_initializer',
            name='custom_objects_initializer',
            output='screen',
            parameters=[custom_objects_init_params],
        ),

        # ── Map server + lifecycle manager ───────────────────────────────────
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'yaml_filename': map_file
            }]
        ),

        Node(
            package='nav2_map_server',
            executable='map_server',
            name='filter_mask_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'yaml_filename': os.path.join(bringup_dir, 'maps', 'keepout_filter_mask.yaml'),
                'topic_name': '/filter_mask',
                'frame_id': 'map',
            }]
        ),

        Node(
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='costmap_filter_info_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'type': 0,
                'filter_info_topic': '/costmap_filter_info',
                'mask_topic': '/filter_mask',
                'base': 0.0,
                'multiplier': 1.0,
            }]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['map_server', 'filter_mask_server', 'costmap_filter_info_server']
            }]
        ),

        # ── Nav2 navigation nodes ────────────────────────────────────────────
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_params],
            remappings=[
                ('cmd_vel', 'cmd_vel'),
            ]
        ),


        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_params]
        ),

        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_params],
            remappings=[
                ('cmd_vel', 'cmd_vel'),
            ]
        ),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_params]
        ),

        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[nav2_params]
        ),



        # ── Opponent: the single source for the controller's safety filter ──
        # (/opponent/estimate) and the costmaps (/opponent_marker).
        Node(
            package='adaptive_strategy',
            executable='opponent_node',
            name='opponent_node',
            output='screen',
            parameters=[os.path.join(get_package_share_directory('adaptive_strategy'),
                                     'config', 'opponent.yaml'),
                        {'use_sim_time': use_sim_time, 'use_beacon': False}]
        ),

        # Lifecycle manager for navigation
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'waypoint_follower',
                ]
            }]
        ),

        # ── SL Lidar C1 ──────────────────────────────────────────────────────
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': '/dev/ttyUSB0',
                'serial_baudrate': 460800,
                'frame_id': 'base_scan',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'Standard',
            }],
            output='screen'
        ),

        # ── CAN bridge (wheels, /odom) + ArUco table-tag localization ───────
        can_bridge_launch,
        aruco_localization_launch,

        # ── STM32 sensor node over CAN: pick spots, free boxes, obstacles, holding ──
        sensor_bridge_launch,

        # ──  GPIO latch start trigger) ─────────
        gpio_launch,

        # ── Robot Application Nodes ──────────────────────────────────────────

        # Game state manager node
        Node(
            package='robot_application',
            executable='game_state_manager.py',
            name='game_state_manager',
            output='screen',
            parameters=[
                os.path.join(app_dir, 'config', 'robot_application.yaml')
            ]
        ),

        # 85-100 s: egg and launcher if inside the start zone, then release_all
        Node(
            package='robot_application',
            executable='post_match_node.py',
            name='post_match',
            output='screen',
        ),

        # ── Actuators: Feetech bus + action engine (pumps/PWM need rp2040_bridge) ─
        Node(
            package='feetech_node',
            executable='feetech_node',
            name='feetech_node',
            output='screen',
            parameters=[os.path.join(get_package_share_directory('feetech_node'),
                                     'config', 'feetech_config.yaml')],
        ),
        Node(
            package='robot_actuators',
            executable='action_engine_node.py',
            name='action_engine',
            output='screen',
        ),
        # The strategy's /face_tool on the real actuators (same contract as the sim)
        Node(
            package='robot_application',
            executable='face_tool_node.py',
            name='face_tool_node',
            output='screen',
        ),

        # ── One log folder per match (bag, events, logs, config, version) ───
        Node(
            package='match_recorder',
            executable='match_recorder',
            name='match_recorder',
            output='screen',
            parameters=[os.path.join(get_package_share_directory('match_recorder'),
                                     'config', 'recorder.yaml')],
        ),

       # ── RViz ─────────────────────────────────────────────────────────────
        # Node(
        #     package='rviz2',
        #     executable='rviz2',
        #     name='rviz2',
        #     arguments=['-d', rviz_config],
        #     output='screen'
        # ),

        # Node(
        #     package='robot_gui',
        #     executable='robot_gui',
        #     name='robot_gui',
        #     parameters=[gui_config],
        #     output='screen',
        #     emulate_tty=True,
        # ),
        
    ])
