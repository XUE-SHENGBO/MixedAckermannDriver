import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():
    ld = LaunchDescription()

    pkg_path = get_package_share_directory('sim_pkg')

    world_path = os.path.join(
        pkg_path, 'worlds', 'car.sdf'
    )

    bridge_path = os.path.join(
        pkg_path, 'config', 'bridge.yaml'
    )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_path],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_path
        }],
        output='screen'
    )

    ld.add_action(bridge)
    ld.add_action(gazebo)

    return ld