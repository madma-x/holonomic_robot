"""Action engine. mock_outputs:=true accepts pump and PWM commands without rp2040_bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mock_outputs', default_value='false'),
        Node(
            package='robot_actuators',
            executable='action_engine_node.py',
            name='action_engine',
            parameters=[{'mock_outputs': ParameterValue(LaunchConfiguration('mock_outputs'),
                                                        value_type=bool)}],
            output='screen',
            emulate_tty=True,
        ),
    ])
