"""Launch the three driver nodes alongside a separately running simulator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('acc', default_value='1.0', description='Acceleration magnitude in m/s²'),
        DeclareLaunchArgument('r', default_value='8.0', description='Turn radius in metres'),
        Node(package='driver_pkg', executable='car_sim', output='screen'),
        Node(package='driver_pkg', executable='main_ctl', output='screen'),
        Node(
            package='driver_pkg', executable='keyboard_teleop', output='screen',
            parameters=[{
                'acc': ParameterValue(LaunchConfiguration('acc'), value_type=float),
                'r': ParameterValue(LaunchConfiguration('r'), value_type=float),
            }],
            on_exit=Shutdown(reason='Keyboard control closed'),
        ),
    ])
