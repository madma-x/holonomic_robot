import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    config = os.path.join(get_package_share_directory('sensor_node_bridge'), 'config', 'bridge.yaml')
    nodes = [Node(package='sensor_node_bridge', executable='sensor_node_bridge',
                  name='sensor_node_bridge', output='screen', parameters=[config])]
    if LaunchConfiguration('sim').perform(context).lower() == 'true':
        nodes.append(Node(package='sensor_node_bridge', executable='sensor_node_sim',
                          name='sensor_node_sim', output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='also run the mock of can_node + STM32'),
        OpaqueFunction(function=launch_setup),
    ])
