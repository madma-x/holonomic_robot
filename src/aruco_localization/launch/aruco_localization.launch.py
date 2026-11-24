import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('aruco_localization'), 'config', 'aruco_config.yaml')
    return LaunchDescription([
        Node(
            package='aruco_localization',
            executable='aruco_node',
            name='aruco_node',
            output='screen',
            parameters=[config],
        )
    ])
