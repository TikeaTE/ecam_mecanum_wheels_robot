from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    ps4_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('mecanum_kinematic'),
                'launch',
                'ps4.launch.py'
            )
        )
    )

    init_can_node = Node(
        package='smart_driver',
        executable='can_initializer',
        name='can_initializer',
        output='screen'
    )

    mecanum_drive_and_odom = Node(
        package='mecanum_kinematic',
        executable='mecanum_drive_and_odom',
        name='mecanum_drive_and_odom',
        output='screen'
    )

    return LaunchDescription([
        init_can_node,
        TimerAction(period=2.0, actions=[mecanum_drive_and_odom]),
        ps4_launch,
    ])