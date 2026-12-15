"""Launch rp2040_bridge; `sim:=true` also starts the firmware simulator on a pty."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

SIM_LINK = '/tmp/rp2040_sim_tty'


def generate_launch_description() -> LaunchDescription:
    sim = LaunchConfiguration('sim')
    port = PythonExpression([f"'{SIM_LINK}' if '", sim, "' == 'true' else '",
                             LaunchConfiguration('port'), "'"])
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        # plain process (not a ROS node): it takes no --ros-args
        ExecuteProcess(cmd=[FindExecutable(name='ros2'), 'run', 'rp2040_bridge', 'rp2040_sim',
                            '--link', SIM_LINK], output='screen', condition=IfCondition(sim)),
        Node(package='rp2040_bridge', executable='rp2040_bridge', name='rp2040_bridge',
             parameters=[{'port': port}], output='screen'),
    ])
