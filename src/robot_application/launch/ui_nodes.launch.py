#!/usr/bin/env python3
"""Launch only the UI: robot_gui (match control and diagnostics)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    gui_config = os.path.join(
        get_package_share_directory('robot_gui'), 'config', 'gui_config.yaml')

    return LaunchDescription([
        Node(
            package='robot_gui',
            executable='robot_gui',
            name='robot_gui',
            parameters=[gui_config],
            output='screen',
            emulate_tty=True,
        ),
    ])
