"""Match recorder. Arguments: team (auto), scenario, root_dir."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('match_recorder'), 'config', 'recorder.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('team', default_value='auto'),
        DeclareLaunchArgument('scenario', default_value=''),
        DeclareLaunchArgument('root_dir', default_value='~/matches'),
        Node(
            package='match_recorder',
            executable='match_recorder',
            name='match_recorder',
            parameters=[config, {
                'team': LaunchConfiguration('team'),
                'scenario': LaunchConfiguration('scenario'),
                'root_dir': LaunchConfiguration('root_dir'),
            }],
            output='screen',
            emulate_tty=True,
        ),
    ])
