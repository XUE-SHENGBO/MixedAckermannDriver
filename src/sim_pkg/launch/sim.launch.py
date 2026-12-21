import os
from uuid import uuid4

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():
    ld = LaunchDescription()

    # 同名世界可能仍在后台运行。GUI、服务端和桥接必须使用同一独立分区。
    partition = LaunchConfiguration('gz_partition')
    ld.add_action(DeclareLaunchArgument(
        'gz_partition', default_value=f'car_{uuid4().hex}',
        description='Gazebo Transport partition shared by this simulator and bridge',
    ))
    ld.add_action(SetEnvironmentVariable('GZ_PARTITION', partition))

    pkg_path = get_package_share_directory('sim_pkg')

    world_path = os.path.join(
        pkg_path, 'worlds', 'car.sdf'
    )

    bridge_path = os.path.join(
        pkg_path, 'config', 'bridge.yaml'
    )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_path],
        on_exit=Shutdown(reason='Gazebo exited'),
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
